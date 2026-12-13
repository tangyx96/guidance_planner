#include <guidance_planner/types/connection.h>

#include <guidance_planner/utils.h>

#include <ros_tools/math.h>

namespace GuidancePlanner
{
    /// 保存两个原始端点指针，端点由图节点容器或调用方持有。调用方负责端点时间顺序和有效期。
    Connection::Connection(Node *a, Node *b)
    {
        a_ = a;
        b_ = b;
    }

    /// 根据配置检查端点位移与起始朝向的点积，以及端点直线距离除以实际持续时间所得的速度。
    /// 开启的门槛必须全部通过，速度须严格小于上限。碰撞可见性由建图时的环境检查处理。
    bool Connection::isValid(Config *config, double orientation) const
    {
        // forward 使用端点位移与起始朝向的夹角；velocity 使用端点直线距离除以 |Δk|*DT。
        // 两个检查独立开关，直线和 Dubins 都沿用这些端点量。碰撞可见性由 Environment 检查。
        // Check if the connection moves forward in the direction of the path
        if (config->enable_forward_filter_)
        {
            // Check if the vector from a to b is in the direction of the robot
            Eigen::Vector2d vec_ab = b_->point_.Pos() - a_->point_.Pos();
            Eigen::Vector2d vec_path(std::cos(orientation), std::sin(orientation));

            vec_ab.normalize();
            vec_path.normalize();
            double dot_product = vec_ab.dot(vec_path);

            bool forward_connection = dot_product >= 0.0; // This means angle <= 90 degrees

            if (!forward_connection)
            {
                PRM_LOG("Connection does not move forward in time");
                return false;
            }
        }

        // Check if the connection velocity is small enough
        if (config->enable_velocity_filter_)
        {

            double delta_dist = (a_->point_.Pos() - b_->point_.Pos()).norm();
            double delta_time = std::abs(a_->point_.Time() - b_->point_.Time()) * Config::DT;
            double vel = delta_dist / delta_time;
            bool vel_satisfies_limits = vel < config->max_velocity_;

            if (!vel_satisfies_limits)
            {
                PRM_LOG("Connection does not satisfy velocity limits");
                return false;
            }
        }

        return true; // Connection is valid
    }

    /// 按边顺序将端点位置追加到积分列表。首边同时追加起点，其余边只加终点以避免重复加入接点。
    void Connection::getIntegrationNodes(bool is_first, std::vector<SpaceTimePoint> &nodes) const
    {
        if (is_first)
            nodes.push_back(a_->point_);

        nodes.push_back(b_->point_);
    }

    // STRAIGHT //

    /// 建立直线边，并由基类保留始末节点指针。边的插值和长度随各端点坐标计算。
    StraightConnection::StraightConnection(Node *a, Node *b) : Connection(a, b) {}

    /// 在归一化参数 s 下线性插值两个端点的完整时空状态。
    /// 允许 0 和 1 附近的微小容差。超出断言范围由断言机制处理。
    SpaceTimePoint StraightConnection::operator()(double s) const // [0-1] -> x
    {
        ROSTOOLS_ASSERT(s >= 0. - 1e-3 && s <= 1. + 1e-3, "StraightConnection only accepts s in [0, 1]");

        return RosTools::InterpolateLinearly(0., 1., s, a_->point_, b_->point_);
    };

    /// 返回两端平面坐标的欧氏距离，用于累计平面弧长和路径取点。
    double StraightConnection::length() const
    {
        return (a_->point_.Pos() - b_->point_.Pos()).norm();
    }

    /// 将两端映射成 (x,y,k*DT) 后计算欧氏距离，用于比较含时间分量的路径长度。
    double StraightConnection::lengthWithTime() const
    {
        return (a_->point_.MapToTime() - b_->point_.MapToTime()).norm();
    }

    // DUBINS //

    /// 根据两个端点的位置、可用航向和配置转弯半径构造前进型最短 Dubins 曲线。
    /// 成功后保存平面弧长，按约 0.05 的比例预采样并累计 (x,y,t) 折线长度。求解失败时保留无效标记。
    DubinsConnection::DubinsConnection(Node *a, Node *b) : Connection(a, b)
    {
        // 用转弯半径构造最短 Dubins 曲线。若状态含航向，则取两端航向，否则都用 0。
        // 沿平面弧长比例线性分配时间。预采样点同时用于估计时空长度和提供积分折线。
        double angle_a = 0.; // Could use the start orientation
        double angle_b = 0.;
        if (a_->point_.numStates() == 3)
        {
            angle_a = a->point_.State()(2);
            angle_b = b->point_.State()(2);
        }

        double q0[] = {a->point_.Pos()(0), a->point_.Pos()(1), angle_a};
        double q1[] = {b->point_.Pos()(0), b->point_.Pos()(1), angle_b};
        double turning_radius = Config::turning_radius_; // 1.0;

        int result = dubins_shortest_path(&path_, q0, q1, turning_radius);

        valid_ = result == 0;

        if (!valid_)
        {
            LOG_ERROR("Error computing the Dubins path");
            return;
        }

        length_ = dubins_path_length(&path_);

        for (double s = 0.; s <= 1.0; s += 0.05)
        {
            sampled_path_.push_back(this->operator()(s));

            if (s > 0)
                length_with_time_ += (sampled_path_.back().MapToTime() - sampled_path_[sampled_path_.size() - 2].MapToTime()).norm();
        }
    }

    /// 将构造时保存的曲线采样点按顺序追加到积分列表，后续边跳过首个采样点。
    /// 采样点给 Homology 提供分段直线近似。
    void DubinsConnection::getIntegrationNodes(bool is_first, std::vector<SpaceTimePoint> &nodes) const
    {
        int start = is_first ? 0 : 1;
        for (int i = start; i < sampled_path_.size(); i++)
            nodes.push_back(sampled_path_[i]);
    }

    /// 将比例 s 变成物理弧长，查询 Dubins 位置和航向。用同一弧长比例对端点时间索引作线性插值。
    /// 返回带时间的状态。仅在端点状态含航向时把采样航向写入返回点。
    SpaceTimePoint DubinsConnection::operator()(double s) const // [0-1] -> x
    {
        s *= length_;

        double out[3];
        dubins_path_sample(&path_, s, out);

        double time = RosTools::InterpolateLinearly(0., length_, s, a_->point_.Time(), b_->point_.Time());

        SpaceTimePoint result;

        result(0) = out[0];
        result(1) = out[1];

        if (a_->point_.numStates() == 3)
        {
            result(2) = out[2]; // Orientation
            result(3) = time;
        }
        else
        {
            result(2) = time;
        }

        return result;
    }

    /// 先要求曲线构造时标记有效，再调用基类检查端点方向和平均速度。
    /// 返回 false 表示 Dubins 求解失败或任一已启用的运动门槛未通过。
    bool DubinsConnection::isValid(Config *config, double orientation) const
    {
        if (!valid_)
            return false;

        return Connection::isValid(config, orientation);
    }

    /// 返回构造时计算的 Dubins 平面弧长缓存。路径级取点使用该值确定这一段在总弧长中的范围。
    double DubinsConnection::length() const
    {
        return length_;
    }

    /// 返回预采样折线在 (x,y,t) 中的累计长度，供局部替换和完整路径排序使用。
    double DubinsConnection::lengthWithTime() const
    {
        return length_with_time_;
    }

} // namespace GuidancePlanner
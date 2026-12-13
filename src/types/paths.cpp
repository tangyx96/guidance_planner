#include <guidance_planner/types/paths.h>

#include <guidance_planner/utils.h>

#include <ros_tools/math.h>
#include <ros_tools/spline.h>

namespace GuidancePlanner
{
    /** @brief Convert a vector of nodes to a path directly */
    /// 从图节点指针构造几何路径，按时间索引排序后用配置的 Straight 或 Dubins 边连接相邻节点。
    /// 累计各边平面长度以支持按归一化弧长取点。边引用原有节点，调用方须保证节点地址存活。
    GeometricPath::GeometricPath(const std::vector<Node *> &nodes)
    {
        // 两种连接器比较和完整路径搜索都走此构造。先按 k 排序，再按配置连接相邻节点，
        // 最后累加各段平面长度，使同一个归一化参数可用于不同节点数的路径。
        std::vector<Node *> sorted_nodes = nodes;

        // 以时间索引排序保证时间不倒退，相同时间的节点没有额外排序键。
        std::sort(sorted_nodes.begin(), sorted_nodes.end(), [](const Node *a, const Node *b)
                  { return a->point_.Time() < b->point_.Time(); });

        for (size_t i = 1; i < sorted_nodes.size(); i++)
        {
            // Connect the nodes
            if (Config::use_dubins_path_)
                connections_.push_back(std::make_shared<DubinsConnection>(sorted_nodes[i - 1], sorted_nodes[i]));
            else
                connections_.push_back(std::make_shared<StraightConnection>(sorted_nodes[i - 1], sorted_nodes[i]));
        }

        ComputeDistanceVector();
    }

    /** @brief Evaluate this path at 0 <= s <= 1
     *  @return Interpolated point in discrete time space (i.e., k in [0, N]) */
    /// 把全路径弧长比例 s 转为目标距离，在累计长度表找到覆盖该距离的边后进行局部插值。
    /// s 不大于零时直接返回起点，其余输入应落在 [0,1]。遍历后未定位到边时抛出异常。
    SpaceTimePoint GeometricPath::operator()(double s) const
    {
        // s 是全路径平面弧长比例。定位到一条边后改用该边的局部比例，返回同时带有 k 的时空点。
        // ROSTOOLS_ASSERT(s >= 0. && s <= 1., "Geometric Path only accepts s in [0, 1]");

        if (s <= 0)
            return GetStart()->point_;

        s *= aggregated_distances_.back(); // Map to [0, D]

        for (size_t c = 0; c < connections_.size(); c++)
        {
            if (s <= aggregated_distances_[c + 1])
            {
                double local_s = s - aggregated_distances_[c];
                local_s = local_s / connections_[c]->length();
                return connections_[c]->operator()(local_s);
            }
        }

        throw std::runtime_error("GeometricPath::operator() - s out of bounds");
        return SpaceTimePoint();
    }

    /// 检查至少包含两条边的局部几何路径，先验证各边，再确认路径两端类型不是连接器。
    /// 启用加速度过滤时，在首点、中间接点、末点的物理时间上构造临时样条，用 10 个时刻检查加速度上限。
    /// 得到结果后缓存在该对象中。起点 k=0 的临时样条使用传入初速度作为边界条件。
    bool GeometricPath::isValid(Config *config,
                                const Eigen::Vector2d &start_velocity, double start_orientation)
    {
        // PRM 用它检查三节点局部路径。逐边检查后要求两端为非 CONNECTOR，
        // 可选的加速度检查用首点、第一条边终点和末点在物理时间 t=k*DT 上拟合临时样条。
        if (validity_checked_) // Cached validity checks
            return valid_;

        validity_checked_ = true;

        ROSTOOLS_ASSERT(connections_.size() >= 2, "Paths must have at least 2 connections");

        // Check all connections
        for (auto &connection : connections_)
        {
            if (!connection->isValid(config, start_orientation))
            {
                valid_ = false;
                return false;
            }
        }

        // Check causality
        bool causality_correct = true;
        causality_correct = causality_correct && GetStart()->type_ != NodeType::CONNECTOR;
        causality_correct = causality_correct && GetEnd()->type_ != NodeType::CONNECTOR;

        if (!causality_correct)
        {
            PRM_LOG("Path is not causal");
            valid_ = false;
            return false;
        }

        // Check accelerations
        if (config->enable_acceleration_filter_)
        {

            std::vector<double> x = {
                GetStart()->point_.Pos()(0),
                connections_[0]->getEnd()->point_.Pos()(0),
                GetEnd()->point_.Pos()(0)};
            std::vector<double> y = {
                GetStart()->point_.Pos()(1),
                connections_[0]->getEnd()->point_.Pos()(1),
                GetEnd()->point_.Pos()(1)};
            std::vector<double> t = {
                GetStart()->point_.Time() * Config::DT,
                connections_[0]->getEnd()->point_.Time() * Config::DT,
                GetEnd()->point_.Time() * Config::DT};

            // Construct a spline (with initial velocity if starting at t = 0)
            RosTools::Spline<2> spline = GetStart()->point_.Time() == 0
                                             ? RosTools::Spline<2>({x, y}, t, start_velocity)
                                             : RosTools::Spline<2>({x, y}, t);

            std::vector<double> evals = RosTools::linspace(t[0], t[2], 10); // Several points along the spline

            for (auto &t : evals)
            {
                auto acc = spline.getAcceleration(t);
                // std::cout << t << ": " << acc.norm() << std::endl;
                if (acc.norm() > config->max_acceleration_)
                {
                    PRM_LOG("Acceleration limits are not satisfied");
                    valid_ = false;
                    return false;
                }
            }
        }

        valid_ = true;
        return true;
    }

    /// 按边顺序收集每条边的起点，再追加最后一条边的终点。
    /// 返回的是指针数组副本，节点所有权留在原容器。调用要求路径有边。
    std::vector<Node *> GeometricPath::GetNodes() const
    {
        std::vector<Node *> nodes;
        for (auto &connection : connections_)
        {
            nodes.push_back(connection->getStart());
        }
        nodes.push_back(connections_.back()->getEnd());

        return nodes;
    }

    /// 从各条边顺序提取适合该连接类型的积分节点，并把首边标志传给边以处理共用端点。
    /// 返回可供 H-signature 逐段积分的时空折线点集。
    std::vector<SpaceTimePoint> GeometricPath::GetIntegrationNodes() const
    {
        // Homology 使用这些时空积分节点。直线边输出端点，Dubins 边输出预采样点，
        // 后续边省略首个积分节点以避免重复纳入相接端点。
        std::vector<SpaceTimePoint> integration_nodes;
        for (size_t c = 0; c < connections_.size(); c++)
        {
            connections_[c]->getIntegrationNodes(c == 0, integration_nodes);
        }
        return integration_nodes;
    }

    /** @brief Evaluate this path at a particular k **/
    /// 生成按整数预测时刻查询的平面位置。先放真实首点，从 k=1 起在线段端点间逐时刻插值，最后追加真实末点。
    /// 该序列用于 Winding，比对时默认完整路径覆盖 k=0..N。它对曲线边仍用端点线性插值。
    std::vector<Eigen::Vector2d> GeometricPath::GetKParameterized() const
    {
        // Winding 的逐时刻位置输入。先放入首点，再从整数 k=1 开始按边端点做平面线性插值，
        // 最后放末点。对 k=0..N 的完整路径，结果与障碍预测索引对齐；局部路径仍从 k=1 填充。

        std::vector<Eigen::Vector2d> points;
        int cur_k = 1;
        points.emplace_back(GetStart()->point_.Pos());

        for (size_t i = 0; i < connections_.size(); i++)
        {
            while (cur_k < connections_[i]->getEnd()->point_.Time())
            {
                points.emplace_back(RosTools::InterpolateLinearly(
                    connections_[i]->getStart()->point_.Time(),
                    connections_[i]->getEnd()->point_.Time(),
                    cur_k,
                    connections_[i]->getStart()->point_.Pos(),
                    connections_[i]->getEnd()->point_.Pos()));

                cur_k++;
            }
        }
        points.emplace_back(GetEnd()->point_.Pos());

        return points;
    }

    /// 返回平面累计弧长表的末值，表示各边平面长度之和。
    double GeometricPath::Length2D() const
    {
        return aggregated_distances_.back();
    }

    /// 累加每条边以 (x,y,t) 度量的长度。直线为两端间距离，Dubins 为预采样折线近似。
    /// 用于完整候选代价及局部相对平滑度。
    double GeometricPath::Length3D() const
    {
        double length = 0.;
        for (auto &connection : connections_)
            length += connection->lengthWithTime(); // Length including the time dimension
        return length;
    }

    /** @brief 局部替换分数为时空总长度除以首末点的平面直线距离后减 1，分数越小越优。 */
    /// 将时空总长度除以首末平面直线距离再减一，作为局部连接器替换分数。
    /// 分数较低更优，端点重合时当前公式未设置独立分支。
    double GeometricPath::RelativeSmoothness() const
    {
        // Length of this path compared to the minimum path
        return Length3D() / RosTools::distance(GetStart()->point_.Pos(), GetEnd()->point_.Pos()) - 1; // Between 0 and inf, higher costs are worse
    }

    /// 以首末平面直线距离除以末点的物理时间，给出基于端点的平均速度。
    /// 分母为末点时刻，计算以常见的 k=0 起步路径为语境。
    double GeometricPath::AverageVelocity() const
    {
        // 2D distance in a straight line, divided by time spend
        return RosTools::distance(GetStart()->point_.Pos(), GetEnd()->point_.Pos()) /
               GetEnd()->point_.MapToTime()(2); // Divide the length by the time
    }

    /** @brief Loop through nodes, get the lowest "k" */
    /// 从路径首边的起点读取时间索引，可为小数。调用方须保证路径有边。
    double GeometricPath::StartTimeIndex() const
    {
        return GetStart()->point_.Time();
    }

    /** @brief Loop through nodes, get the highest "k" */
    /// 从路径末边的终点读取时间索引，可为小数。完整候选一般返回 N。
    double GeometricPath::EndTimeIndex() const
    {
        return GetEnd()->point_.Time();
    }

    /** @brief Return this path as a vector of Eigen::Vector3d */
    /// 将所有边的起点和最后一条边的终点转为向量序列，第三分量使用未乘 DT 的 k。
    std::vector<Eigen::Vector3d> GeometricPath::AsVectorOfVector3d()
    {
        std::vector<Eigen::Vector3d> result;

        for (auto &connection : connections_)
            result.emplace_back(connection->getStart()->point_.PosTime());

        result.emplace_back(GetEnd()->point_.PosTime());
        return result;
    }

    /// 遍历边起点及末边终点，按节点 ID 检查成员关系。
    /// 图传播用该接口定位包含指定连接器的首条已保留路径。
    bool GeometricPath::ContainsNode(const Node &node) const
    {
        for (auto &connection : connections_)
        {
            if (connection->getStart()->id_ == node.id_)
                return true;
        }
        if (GetEnd()->id_ == node.id_)
            return true;

        return false;
    }

    /// 清空连接对象列表。重新使用前需由路径构造或赋值恢复连接与累计弧长，访问端点要求有边。
    void GeometricPath::Clear() { connections_.clear(); }

    /// 重建累计平面长度表。先写入零，再按边顺序将前缀长度逐项加入，结果元素数是连接数加一。
    void GeometricPath::ComputeDistanceVector()
    {
        aggregated_distances_.clear();
        aggregated_distances_.reserve(connections_.size() + 1); // Allocate space

        aggregated_distances_.push_back(0.);

        double cur_dist = 0.;
        for (auto &connection : connections_)
        {
            cur_dist += connection->length();
            aggregated_distances_.push_back(cur_dist);
        }
    }

    /// 返回第一条边引用的起始节点指针，要求路径已经包含连接。
    Node *GeometricPath::GetStart() const { return connections_[0]->getStart(); }
    /// 返回最后一条边引用的末节点指针，完整路径用它关联目标代价。
    Node *GeometricPath::GetEnd() const { return connections_.back()->getEnd(); }

    /// 实现拓扑缓存键的结构相等。先检查连接数，再按顺序比较连接起点 ID 和末边终点 ID。
    /// 对应边起点均为 GOAL 时跳过该轮比较。两条路径拓扑等价由单独的比较器判定。
    bool operator==(const GeometricPath &a, const GeometricPath &b)
    {
        // 这是积分或绕行角缓存使用的结构相等判断。比较连接数和节点 ID，拓扑等价由比较器另行计算。

        if (a.GetConnections().size() != b.GetConnections().size())
            return false;

        for (size_t i = 0; i < a.GetConnections().size(); i++)
        {
            // If we do not have two goals (they are always equal)
            if (!(a.GetConnections()[i]->getStart()->type_ == NodeType::GOAL &&
                  b.GetConnections()[i]->getStart()->type_ == NodeType::GOAL))
            {
                if (a.GetConnections()[i]->getStart()->id_ != b.GetConnections()[i]->getStart()->id_) // Then if they do not have the same ID, these are not the same paths!
                    return false;

                if (i == a.GetConnections().size() - 1)
                {
                    if (a.GetConnections()[i]->getEnd()->id_ != b.GetConnections()[i]->getEnd()->id_) // Then if they do not have the same ID, these are not the same paths!
                        return false;
                }
            }
        }

        return true;
    }

    /// 按路径顺序把节点输出到调试流，先输出各边起点，再输出最后一个终点。返回原流以供拼接。
    std::ostream &operator<<(std::ostream &stream, const GeometricPath &path)
    {
        stream << "Path: [";
        for (auto &connection : path.GetConnections())
        {
            stream << *connection->getStart() << ", ";
        }
        stream << *path.GetEnd() << ", ";
        stream << "\b\b]";

        return stream;
    }

    /// 复制调用方的节点列表到对象自己的存储，再用该存储中各元素的地址建立几何路径。
    /// 对象拥有几何节点，图清空后仍可使用自持节点。
    StandaloneGeometricPath::StandaloneGeometricPath(const std::list<Node> &nodes)
    {
        saved_nodes_ = nodes;

        std::vector<Node *> node_ptrs;
        for (auto &node : saved_nodes_)
            node_ptrs.push_back(&node);

        path = GeometricPath(node_ptrs);
    }

    /// 从 other 取出并复制每个节点以保留几何值，同时用 other 的原节点地址初始化内部路径。
    /// 隐式转换时会从自己的 saved_nodes_ 重新构建边，供跨帧比较使用。
    StandaloneGeometricPath::StandaloneGeometricPath(const GeometricPath &other)
    {
        // 拷贝各节点以保存本帧几何。转换运算符会从 saved_nodes_ 重新构建路径的节点引用。
        saved_nodes_.clear();
        for (auto &node : other.GetNodes())
            saved_nodes_.emplace_back(*node);

        path = GeometricPath(other.GetNodes());
    }

    // To cast to a GeometricPath
    /// 收集对象自有节点的地址重建 path 并返回其可修改引用。
    /// 转换会更新内部的路径对象，使计算不依赖原图节点继续存活。
    StandaloneGeometricPath::operator GeometricPath &()
    {
        // 输出参与跨帧比较时由本对象拥有的节点重建边，避开已清空的 PRM 图节点。
        std::vector<Node *> node_ptrs;
        for (auto &node : saved_nodes_)
            node_ptrs.push_back(&node);

        path = GeometricPath(node_ptrs);

        return path;
    }

    /// 分配大小为 2*num_objects 的可用 ID 池，全部初始标为可用。
    /// 全局类别跟踪用它同时容纳历史占位和本轮新类别。
    IDAssigner::IDAssigner(int num_objects)
    {
        IDs_.resize(num_objects * 2, true);
    }

    /// 从低到高找到第一个尚未使用的 ID，标记后返回。全部槽位用完则返回 -1。
    int IDAssigner::GetID()
    {
        for (size_t i = 0; i < IDs_.size(); i++)
        {
            if (IDs_[i])
            {
                IDs_[i] = false;
                return i;
            }
        }

        return -1;
    }

    /// 将已有 ID 在池中标为占用，避免后续 GetID 重新发放。调用方须保证 ID 范围有效。
    void IDAssigner::MarkIDAsUsed(int ID)
    {

        IDs_[ID] = false;
    }
}
#include <guidance_planner/sampler.h>

#include <ros_tools/logging.h>
#include <ros_tools/visuals.h>

#include <functional>

namespace GuidancePlanner
{
    /// 保存配置引用，按当前样本数分配槽位，初始化采样边界与种子，并绑定默认均匀采样。
    /// 第一轮均匀生成样本前由 SetRange 用实际起终点覆盖零边界。
    Sampler::Sampler(Config *config)
        : config_(config)
    {
        samples_.resize(config_->n_samples_);

        min_ = SpaceTimePoint::PVector::Zero();
        max_ = SpaceTimePoint::PVector::Zero();
        range_ = SpaceTimePoint::PVector::Zero();

        random_generator_ = RosTools::RandomGenerator(config_->seed_);

        SetSampleMethod("Uniform");
    }

    /// 将 Uniform 或 UniformWithOrientation 名称绑定到指定成员函数，由 DrawSample 统一调用。
    /// 其他字符串只经过日志，不更换当前绑定函数。
    void Sampler::SetSampleMethod(const std::string &&method)
    {
        LOG_VALUE("Sampling Method", method);
        if (method == "Uniform")
            sample_function_ptr_ = std::bind(&Sampler::SampleUniformly, this, std::placeholders::_1);
        else if (method == "UniformWithOrientation")
            sample_function_ptr_ = std::bind(&Sampler::SampleUniformlyWithOrientation, this, std::placeholders::_1);
    }

    /// 捕获参考线共享指针和走廊参数，纵向区间长度为 max_s-cur_s，横向区间为 [-left,right]。
    /// DrawSample 此后使用 SampleAlongPath，直到主动更换绑定。
    void Sampler::SampleAlongReferencePath(std::shared_ptr<RosTools::Spline2D> reference_path,
                                           const double cur_s, const double max_s,
                                           double road_width_left, double road_width_right)
    {
        // 将采样函数切换为参考线走廊。每次采样独立抽取纵向参数、横向偏移和时间索引。
        sample_function_ptr_ = std::bind(&Sampler::SampleAlongPath, this, std::placeholders::_1,
                                         reference_path,
                                         cur_s, max_s - cur_s,
                                         -road_width_left, road_width_left + road_width_right);
    }

    /// 从 start 初始化每个坐标轴的上下限，遍历所有目标状态扩展包围盒。
    /// 每侧增加 sample_margin_/2 后计算 range_，近零的平面范围触发告警。
    void Sampler::SetRange(const SpaceTimePoint::PVector &start, const std::vector<Goal> &goals)
    {
        // 默认均匀采样使用投影后起点与有效目标的轴对齐包围盒，每侧扩展 margin / 2。
        min_ = start;
        max_ = start;

        // Compute the range of the planning space (between start and goals)
        for (auto &goal : goals)
        {
            for (int i = 0; i < SpaceTimePoint::numPositions(); i++)
            {
                min_(i) = std::min(goal.pos(i), min_(i));
                max_(i) = std::max(goal.pos(i), max_(i));
            }
        }
        min_ -= 0.5 * config_->sample_margin_ * SpaceTimePoint::PVector::Ones();
        max_ += 0.5 * config_->sample_margin_ * SpaceTimePoint::PVector::Ones();

        range_ = max_ - min_;

        if (range_.norm() < 1e-3)
            LOG_WARN("The PRM sampling range is zero!");
    }

    /// 开启 visualize_all_samples_ 时，把成功样本换算为 (x,y,t) 并发布点标记。
    /// 此处的成功表示采样碰撞检查通过，样本可能并未进入可见图。
    void Sampler::Visualize() const
    {
        if (!config_->visualize_all_samples_)
            return;

        auto &sample_visuals = VISUALS.getPublisher("guidance_planner/samples");
        auto &samples = sample_visuals.getNewPointMarker("SPHERE");
        samples.setScale(.15, .15, .15);
        samples.setColorInt(0);

        for (auto &sample : samples_)
        {
            if (sample.success)
                samples.addPointMarker(sample.point.MapToTime());
        }
        sample_visuals.publish();
    }

    /// 用配置当前的种子构造新的随机生成器，重置后续抽样序列。采样函数绑定与样本槽位保留。
    void Sampler::Reset()
    {
        random_generator_ = RosTools::RandomGenerator(config_->seed_);
    }

    /// 清空旧样本并按配置重新分配槽位。新槽位的 success 从 true 开始，之后由碰撞复查更新。
    void Sampler::Clear()
    {
        samples_.clear();
        samples_.resize(config_->n_samples_);
    }

    /// 用当前绑定的采样函数生成指定槽位内容，并返回槽位引用。
    /// sample_index 须落在当前缓冲区范围内，调用方可继续修改该槽位的点或成功标记。
    Sample &Sampler::DrawSample(int sample_index)
    {
        return sample_function_ptr_(sample_index);
    }

    /// 对每个平面维度从上下限之间独立抽取坐标，时间索引由 Int(N-2)+1 给出。
    /// 直接写入 sample_index 所指向的预分配槽位并返回引用。
    Sample &Sampler::SampleUniformly(int sample_index)
    {
        // 几何位置按各轴独立均匀采样。时间索引调用 Int(N - 2) + 1，边界时刻由起点和目标占用。
        Sample &sample = samples_[sample_index];

        // Sample positions uniformly
        for (int i = 0; i < SpaceTimePoint::numPositions(); i++)
            sample.point(i) = min_(i) + random_generator_.Double() * range_(i);

        // Sample time [DISCRETE TIME]
        sample.point.SetTime(random_generator_.Int(Config::N - 2) + 1);

        return sample;
    }

    /// 独立抽取纵向参数、横向偏移和规划时间。将参考线位置与法向偏移合成一个时空点，写入给定槽位。
    /// reference_path 为空时记录告警，由 SampleUniformly 生成该槽位内容。
    Sample &Sampler::SampleAlongPath(int sample_index,
                                     std::shared_ptr<RosTools::Spline2D> reference_path,
                                     double min_s, double range_s,
                                     double min_lat, double range_lat)
    {
        if (reference_path == nullptr)
        {
            LOG_WARN("Reference path not supplied for sampling");
            return SampleUniformly(sample_index);
        }
        Sample &sample = samples_[sample_index];

        // Sample along the longitudinal and lateral position on the path
        double s = min_s + random_generator_.Double() * range_s;
        double y_dev = min_lat + random_generator_.Double() * range_lat;
        auto &point = reference_path->getPoint(s) + reference_path->getOrthogonal(s) * y_dev;

        sample.point = SpaceTimePoint(point(0), point(1),
                                      random_generator_.Int(Config::N - 2) + 1);

        return sample;
    }

    /// 先生成均匀位置和时间，再把弧度航向写到紧跟平面坐标的状态分量。
    /// 航向按 0.785398-π/2+π*U 抽样，调用以存在独立航向分量为前提。
    Sample &Sampler::SampleUniformlyWithOrientation(int sample_index)
    {
        SampleUniformly(sample_index);
        Sample &sample = samples_[sample_index];

        int orientation_index = SpaceTimePoint::numPositions(); // Assume orientation comes after the position
        sample.point(orientation_index) = 0.785398 - 0.5 * M_PI + M_PI * random_generator_.Double();
        return sample;
    }

}
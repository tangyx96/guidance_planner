#include "guidance_planner/homotopy_comparison/winding_angle.h"

#include <ros_tools/math.h>
#include <ros_tools/visuals.h>

#include <guidance_planner/environment.h>

#include <guidance_planner/types/paths.h>

namespace GuidancePlanner
{
    /// 保存构造参数中的常速度开关。绕行角计算本身读取逐步障碍预测，绕行阈值可由 PRM::Init 后续设置。
    WindingAngle::WindingAngle(bool assume_constant_velocity)
        : assume_constant_velocity_(assume_constant_velocity)
    {
    }

    /** @brief: https://ieeexplore.ieee.org/stamp/stamp.jsp?arnumber=9954157&casa_token=x7zXpwRfVgEAAAAA:ODmnNaMz5gIHozQKDtdkuvOet9Vs1P4_n0an85_Zy_OF8ODg1_1dP6dc4TBAH1FRpTyuQdsCow&tag=1 */
    /** @note: Does not yet support paths that do not start at 0 time */
    /// 将两条路径按整数时刻取成位置序列，逐障碍计算有符号累计绕行角并记录各自通过阈值的次数。
    /// 双方都绕过同一障碍且符号相反时判不同。use_non_passing 打开时还区分零次绕行和至少一次绕行。
    /// 比较要求路径采样和障碍预测覆盖循环读取到的下标，等价条件对局部短路径无专门对齐逻辑。
    bool WindingAngle::AreEquivalent(const GeometricPath &a, const GeometricPath &b, Environment &environment, bool compute_all)
    {
        // 对每个动态障碍，只有两条路径的角度绝对值都达到阈值且符号相反才立即判不同。
        // use_non_passing 另区分整条路径零次绕行与至少绕行一次。这一规则允许中间路径
        // 分别与两个绕行方向等价，因此贪心去重的顺序会影响代表集合。
        (void)compute_all;

        // Retrieve cached h values over the obstacles (i.e., a vector)
        std::vector<double> &cached_a = cached_values_[a]; // Note: will create the cache if it does not exist
        std::vector<double> &cached_b = cached_values_[b]; // Note: will create the cache if it does not exist

        auto &obstacles = environment.GetDynamicObstacles();

        const std::vector<Eigen::Vector2d> a_positions = a.GetKParameterized();
        const std::vector<Eigen::Vector2d> b_positions = b.GetKParameterized();

        int total_a_passes = 0;
        int total_b_passes = 0;

        // For each obstacle
        for (size_t obstacle_id = 0; obstacle_id < obstacles.size(); obstacle_id++)
        {
            const auto &obstacle = obstacles[obstacle_id];

            // Ignore obstacles far away
            // if (RosTools::distance(obstacle.positions_[0], a_positions[0]) > 20. &&
            //     RosTools::distance(obstacle.positions_.back(), a_positions.back()) > 20.)
            // {
            //     continue;
            // }

            // if (RosTools::distance(obstacle.positions_[0], b_positions[0]) > 20. &&
            //     RosTools::distance(obstacle.positions_.back(), b_positions.back()) > 20.)
            // {
            //     continue;
            // }

            double lambda_a = ComputeWindingAngle(obstacle_id, cached_a, a_positions, obstacle.positions_);
            double lambda_b = ComputeWindingAngle(obstacle_id, cached_b, b_positions, obstacle.positions_);

            // Winding angles must be large enough to indicate passing
            bool a_passes = std::abs(lambda_a) >= pass_threshold_;
            bool b_passes = std::abs(lambda_b) >= pass_threshold_;
            if (a_passes)
                total_a_passes++;
            if (b_passes)
                total_b_passes++;

            if (a_passes && b_passes)
            {
                if (RosTools::sgn(lambda_a) != RosTools::sgn(lambda_b))
                {
                    return false;
                }
            }
        }

        if (Config::use_non_passing_) // A path that passes no obstacles is distinct from ones that do
        {
            if (total_a_passes == 0 && total_b_passes != 0)
                return false;

            if (total_b_passes == 0 && total_a_passes != 0)
                return false;
        }

        return true; // 没有触发差异条件即判等价，具体角度值可以不同。
    }

    /// 按障碍下标复用缓存，未命中则读取 robot_prediction[k]-obstacle_prediction[k] 的 atan2 方位角。
    /// 循环为 k=0..N-1，从 k=2 开始累加归一化相邻角差，返回带符号弧度并顺序追加进缓存。
    double WindingAngle::ComputeWindingAngle(const int obstacle_id,
                                             std::vector<double> &cached_lambda,
                                             const std::vector<Eigen::Vector2d> &robot_prediction,
                                             const std::vector<Eigen::Vector2d> &obstacle_prediction)
    {
        // 使用机器人位置相对障碍中心的方位角，angularDifference 处理跨越 ±π 的角度跳变。
        // 循环读取 k=0..N-1，实际只在 k>1 时累加，因此 k=0→1 和最后到 k=N 的角差不计入。

        if (obstacle_id < (int)cached_lambda.size())
            return cached_lambda[obstacle_id]; // Retrieve from cache

        double lambda = 0.;
        double prev_angle;

        for (int k = 0; k < Config::N; k++)
        {
            // Compute the winding angle for the obstacle
            Eigen::Vector2d relative_position = robot_prediction[k] - obstacle_prediction[k];
            double angle = std::atan2(relative_position(1), relative_position(0)); // Current angle

            if (k > 1)
                lambda += RosTools::angularDifference(prev_angle, angle); // angle - prev_angle, but safe

            prev_angle = angle;
        }

        cached_lambda.push_back(lambda); // Save to cache

        return lambda;
    }

    /// 清空所有几何路径的逐障碍绕行角缓存。PRM 每轮重建图之前调用，下一轮用新预测重新积分角差。
    void WindingAngle::Clear()
    {
        cached_values_.clear();
    }

} // namespace GuidancePlanner
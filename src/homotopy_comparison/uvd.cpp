#include <guidance_planner/homotopy_comparison/uvd.h>

#include <guidance_planner/types/paths.h>
#include <guidance_planner/environment.h>

#include <Eigen/Dense>

namespace GuidancePlanner
{
    /// 在两条几何路径各自的平面总弧长上取 20 个同百分比点，包含首尾，对应点可具有不同时间索引。
    /// 每对点用本轮环境检查时空连线。任一阻挡则返回 false，所有连线可见则返回 true。compute_all 未使用。
    bool UVD::AreEquivalent(const GeometricPath &a, const GeometricPath &b, Environment &environment, bool compute_all)
    {
        // 在两条路径上分别按各自平面弧长取 20 个同百分比点，包含两端。
        // 对应点的时间索引可以不同；用时空直线可见性检查逐对连线，有一条被挡即判不同。
        (void)compute_all;
        /** @note Space-time 3D UVD */
        // Instead of a time index, we have a path index to sample over [0-1]. Each sample is a point in 3D space-time
        Eigen::VectorXd path_indices = Eigen::VectorXd::LinSpaced(20, 0., 1.); /** @todo samples as configuration parameter */

        for (int i = 0; i < path_indices.size(); i++) /** @todo exclude start and finish */
        {
            if (!environment.IsVisible(a(path_indices(i)), b(path_indices(i))))
                return false;
        }

        return true; // If no collisions occured - paths are homotopic equivalents
    }
} // namespace GuidancePlanner
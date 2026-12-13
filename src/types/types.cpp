#include <guidance_planner/types/types.h>

#include <ros_tools/logging.h>

namespace GuidancePlanner
{

    /// 按给定容量初始化轨迹颜色池，调用 Reset 将所有色号设成可用。
    ColorManager::ColorManager(int size)
    {
        Reset(size);
    }

    /// 用给定容量重建颜色占用数组，使所有色号在新一轮类别匹配时都可认领。
    void ColorManager::Reset(int size) { color_idxs = std::vector<bool>(size, false); }

    /// 将指定颜色索引置为未占用，可被下一次认领重用。调用方须确保索引属于当前颜色池。
    void ColorManager::ReleaseColor(int idx)
    {
        color_idxs[idx] = false;
    }

    /// 尝试占用一个指定色号，适用于继承旧拓扑类别时保留颜色。
    /// 已占用时返回 false。尚可用时标记占用并返回 true。
    bool ColorManager::ClaimColor(int idx)
    {
        if (color_idxs[idx])
            return false;

        color_idxs[idx] = true;
        return true;
    }

    /// 从最小索引开始分配第一个空闲色号并标记占用。颜色池耗尽时抛出 runtime_error。
    int ColorManager::GetColor()
    {
        for (size_t i = 0; i < color_idxs.size(); i++)
        {
            if (!color_idxs[i])
            {
                color_idxs[i] = true;
                return i;
            }
        }

        throw std::runtime_error("No colors available (too many trajectories!)");
    }

    /// 按恒定速度构造动态障碍预测。第 0 项放 pos，此后每步增加 velocity*dt，共记录 N+1 个位置。
    /// 所有时间步共用传入半径，并保留调用方指定的障碍 ID。
    Obstacle::Obstacle(int id, const Eigen::Vector2d &pos, const Eigen::Vector2d &velocity, double dt, int N, double radius)
        : id_(id), radius_(radius)
    {
        Eigen::Vector2d cur_pos = pos;
        for (int k = 0; k < N + 1; k++) // Include the initial position
        {
            positions_.push_back(cur_pos);
            cur_pos += velocity * dt;
        }
    }

    /// 从显式中心位置序列构造动态障碍，按值保存序列、ID 和固定半径。
    /// 当前构造器不检查预测长度，GlobalGuidance 装载时处理规划窗长度。
    Obstacle::Obstacle(int id, const std::vector<Eigen::Vector2d> &positions, double radius)
    {
        id_ = id;
        positions_ = positions;
        radius_ = radius;
    }

    // Node::Node(int id, const SpaceTimePoint &point, const NodeType &node_type)
    //     : id_(id), point_(point)
    // {
    //     type_ = node_type;
    //     replaced_ = false;
    // }

    // Node::Node(int id, const Node &other) : id_(id), point_(other.point_)
    // {
    //     type_ = other.type_;
    //     replaced_ = false;
    // }

    // bool Node::ReplaceNeighbour(Node *node_to_replace, Node *new_node)
    // {
    //     for (auto &neighbour : neighbours_) // Always use references in these loops
    //     {
    //         if (neighbour->id_ == node_to_replace->id_) // To be sure, using the values not the pointers
    //         {
    //             neighbour = new_node;              // Replace the neighbour
    //             node_to_replace->replaced_ = true; // The neighbour was replaced
    //             return true;
    //         }
    //     }

    //     return false;
    // }

    // // double Node::DistanceTo(const Node &other) { return (other.point_.MapToTime() - this->point_.MapToTime()).norm(); }
    // double Node::DistanceTo(const Node &other)
    // {
    //     return (other.point_.MapToTime(Config::DT) - point_.MapToTime(Config::DT)).norm();
    // }
}
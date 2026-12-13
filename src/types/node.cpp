#include <guidance_planner/types/node.h>

#include <guidance_planner/config.h> // Remove later

namespace GuidancePlanner
{
    /// 依据指定 ID、时空点和节点类型建立新节点。初始未替换且邻接表为空，由图增边函数填充。
    Node::Node(int id, const SpaceTimePoint &point, const NodeType &node_type) : id_(id), point_(point)
    {
        type_ = node_type;
        replaced_ = false;
    }

    /// 用 other 的位置和类型重建节点，并使用调用方给定的新 ID。
    /// 初始替换状态复位且邻接为空，便于将上一帧几何点加入新图。
    Node::Node(int id, const Node &other) : id_(id), point_(other.point_)
    {
        // 用上一帧节点恢复点和类型，并分配本帧 ID。邻接表由当前图重新建立。
        type_ = other.type_;
        replaced_ = false;
    }

    /// 在本节点邻接表按 ID 找旧邻居，首次命中时将入口指向 new_node，并标记传入的旧节点被替换。
    /// 已替换一个邻接项时返回 true，未命中时返回 false。
    bool Node::ReplaceNeighbour(Node *node_to_replace, Node *new_node)
    {
        // 按 ID 找到一个邻接入口，替换指针并标记旧节点。旧节点地址仍保留到图被清空。
        for (auto &neighbour : neighbours_)
        {
            if (neighbour->id_ == node_to_replace->id_)
            {
                neighbour = new_node;
                node_to_replace->replaced_ = true;
                return true;
            }
        }

        return false;
    }

    /// 返回两个节点在 (x,y,k*DT) 中的欧氏距离。使用物理时间秒作为第三坐标。
    double Node::DistanceTo(const Node &other)
    {
        return (other.point_.MapToTime() - point_.MapToTime()).norm();
    }

    /// 只按 id_ 判断两个节点是否视为同一节点。位置、节点类型和邻接状态不参与此相等关系。
    bool operator==(const Node &lhs, const Node &rhs)
    {
        return lhs.id_ == rhs.id_;
    }

    /// 输出供调试使用的节点类别与编号，连接器、目标和 guard 分别使用 C、GOAL 和 G 前缀。
    /// 已替换节点不追加文字，所有分支都返回同一输出流供继续串接。
    std::ostream &operator<<(std::ostream &stream, const Node &node)
    {
        if (node.replaced_)
            return stream;

        if (node.type_ == NodeType::CONNECTOR)
            stream << "C" << node.id_;
        else if (node.type_ == NodeType::GOAL)
            stream << "GOAL" << node.id_;
        else
            stream << "G" << node.id_;

        return stream;
    }
} // namespace GuidancePlanner

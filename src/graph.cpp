

#include <guidance_planner/graph.h>

#include <guidance_planner/types/types.h>

#include <guidance_planner/utils.h>

#include <ros_tools/logging.h>
#include <ros_tools/visuals.h>

namespace GuidancePlanner
{

    /// 向当前图放入 k=0 的起点和 k=N 的单个目标，两者类型均为 GUARD，ID 为 -1、-2。
    /// 重建 goal_nodes_ 并保存起点地址。调用方负责在初始化前清空旧节点。
    void Graph::Initialize(const SpaceTimePoint::TVector &start, const Goal &goal)
    {
        nodes_.emplace_back(-1, SpaceTimePoint(start, 0), NodeType::GUARD); // Add start
        start_node_ = &nodes_.back();

        goal_nodes_.clear();
        nodes_.emplace_back(-2, SpaceTimePoint(goal.pos, Config::N), NodeType::GUARD); // Add goal
        goal_nodes_.push_back(&nodes_.back());
    }

    /// 从已排序目标建立主流程的初始图。起点是 -1 号 guard，每个目标各自成为 k=N 的 GOAL。
    /// 目标按输入顺序取 -2、-3 等 ID，并回写 Goal::node，后续可用图节点查找目标代价。
    void Graph::Initialize(const SpaceTimePoint::TVector &start, std::vector<Goal> &goals)
    {
        // PRM 主流程使用这个多目标重载。初始图只有起点和目标，没有边；
        // 目标按输入顺序取负 ID，同时回写 Goal::node，后续可用节点 ID 查成本。
        nodes_.emplace_back(-1, SpaceTimePoint(start, 0), NodeType::GUARD); // Add start
        start_node_ = &nodes_.back();

        goal_nodes_.clear();
        for (auto &goal : goals) // Create multiple goals
        {
            nodes_.emplace_back(-(int)goal_nodes_.size() - 2, SpaceTimePoint(goal.pos, Config::N), NodeType::GOAL); // Add goal
            goal_nodes_.push_back(&nodes_.back());
            goal.node = &nodes_.back();
        }
    }

    /// 将 node 按值追加到持有节点的 list，返回新元素地址，用于建立邻接。
    /// 继续追加节点不会使现有地址失效。Clear 会释放所有节点。
    Node *Graph::AddNode(const Node &node)
    {

        nodes_.emplace_back(node);
        auto *result = &(nodes_.back());

        return result;
    }

    /// 输入必须恰好含两个端点。逐对比较两端的邻接项，按 ID 相同或两项均为 GOAL 判匹配。
    /// 返回所有命中项在第一侧的指针，局部连接器去重依赖此交集缩小比较范围。
    std::vector<Node *> Graph::GetSharedNeighbours(const std::vector<Node *> &nodes)
    {
        // 查两个端点邻接表的交集，返回第一侧的邻居。常用路径是通过相同 ID 找公共连接器；
        // 两项都为 GOAL 时也视为匹配，这个分支检查的是邻居自身的类型。
        ROSTOOLS_ASSERT(nodes.size() == 2, "Expected 2 guards, but the number of nodes are not 2"); // Function only checks neighbours shared between 2 nodes

        std::vector<Node *> shared_neighbours;

        for (auto &neighbour : nodes[0]->neighbours_) // For neighbours of the first node
        {
            for (auto &other_neighbour : nodes[1]->neighbours_) // For neighbours of the second node
            {
                if (neighbour->id_ == other_neighbour->id_ ||
                    (neighbour->type_ == NodeType::GOAL &&
                     other_neighbour->type_ == NodeType::GOAL)) // If neighbours are the same, add them to the shared neighbours
                    shared_neighbours.push_back(neighbour);
            }
        }

        return shared_neighbours;
    }

    /// 返回当前连接器 ID 计数值并递增。Clear 将计数恢复为 0。起点和目标 ID 在 Initialize 中另行分配。
    int Graph::GetNodeID()
    {
        int return_id = current_id_;
        current_id_++;
        return return_id;
    }

    /// 将节点和 guard 的邻接边加到 PRM 调试标记，使用 (x,y,t) 坐标并按类型设置颜色。
    /// 已替换连接器的点不绘制，节点总数另用于调试输出。
    void Graph::Visualize()
    {
        auto &ros_visuals = VISUALS.getPublisher("PRM");
        auto &sphere = ros_visuals.getNewPointMarker("SPHERE");
        sphere.setScale(0.3, 0.3, 0.3);

        auto &edge = ros_visuals.getNewLine();
        edge.setScale(0.1, 0.1);
        edge.setColor(0., 0., 0., 1.0);

        int num_guards = 0;
        int num_connectors = 0;
        for (auto &node : nodes_)
        {
            ROSTOOLS_ASSERT(node.type_ != NodeType::NONE, "Node type needs to be defined for all nodes.");
            if (node.type_ == NodeType::GUARD)
            {
                num_guards++;
                if (node.id_ < 0)
                    sphere.setColor(1., 0.0, 0.0);
                else
                    sphere.setColor(249. / 256., 142. / 256., 9. / 256., 1.);

                sphere.addPointMarker(node.point_.MapToTime());
            }
            else
            {
                num_connectors++;

                // Any connector that was not replaced
                if (!node.replaced_)
                {
                    // Node coloring (disabled)
                    // if (node.belongs_to_path_ >= 0)
                    //   sphere.setColorInt(node.belongs_to_path_, config_->n_paths_);
                    // else
                    sphere.setColor(0.2, 0.2, 0.2, 1.0);

                    Eigen::Vector3d node_pose = node.point_.MapToTime();
                    sphere.addPointMarker(node_pose);
                }
            }

            if (node.type_ == NodeType::GUARD) // Guards have the correct set of neighbours
            {
                for (auto &neighbour : node.neighbours_)
                {
                    edge.addLine(node.point_.MapToTime(), neighbour->point_.MapToTime());
                }
            }
        }

        PRM_LOG("In total: " << num_guards << " Guards & " << num_connectors << " Connectors");
    }

    /// 删除 list 中全部节点并重置自增 ID。所有旧图节点地址从此失效，起点和目标指针由随后 Initialize 重新设置。
    void Graph::Clear()
    {
        nodes_.clear();
        current_id_ = 0;
    }

    /// 按 list 顺序将图节点交给流输出运算符。输出只包含节点文本，不遍历边或修改状态。
    void Graph::Print()
    {
        for (auto &node : nodes_)
        {
            std::cout << "Node: " << node << std::endl;
        }
    }
} // namespace GuidancePlanner
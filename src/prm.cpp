#include "guidance_planner/prm.h"

#include <guidance_planner/graph.h>

#include <guidance_planner/environment.h>
#include <guidance_planner/sampler.h>

#include <guidance_planner/homotopy_comparison/homology.h>
#include <guidance_planner/homotopy_comparison/uvd.h>
#include <guidance_planner/homotopy_comparison/winding_angle.h>

#include <guidance_planner/utils.h>

#include <ros_tools/profiling.h>
#include <ros_tools/math.h>
#include <ros_tools/data_saver.h>
#include <ros_tools/visuals.h>

namespace GuidancePlanner
{

  /// 通过智能指针成员释放图、比较器、采样器和环境。由外部持有的 Config 指针只用于访问配置。
  PRM::~PRM() {}

  /// 构造 PRM 对象。资源及采样方法在显式调用 Init 时建立，因此运行前需完成初始化。
  PRM::PRM() {}

  /// 保存配置引用并分配图、普通环境和采样器。三状态点采用含航向的采样方法。
  /// 按配置实例化 UVD、Winding、None 或默认 Homology。绕行阈值和常速度预测分别传给其对应实现。
  void PRM::Init(Config *config)
  {
    // 建图、完整路径去重和跨帧匹配共用这个比较器。None 对任意两条路径都返回不等价。
    config_ = config;

    graph_.reset(new Graph(config));

    environment_ = std::make_shared<Environment>();
    environment_->Init();

    sampler_ = std::make_shared<Sampler>(config_); // Default: Uniform sampling
    if (SpaceTimePoint::numStates() == 3)
    {
      sampler_->SetSampleMethod("UniformWithOrientation");
    }

    if (Config::use_dubins_path_)
      LOG_VALUE("Connection Type", "Dubins Path");
    else
      LOG_VALUE("Connection Type", "Straight Path");

    if (config_->topology_comparison_function_ == "UVD")
    {
      topology_comparison_.reset(new UVD());
      LOG_VALUE("Topology Comparison", "UVD");
    }
    else if (config_->topology_comparison_function_ == "None")
    {
      topology_comparison_.reset(new NoHomotopyComparison());
      LOG_VALUE("Topology Comparison", "None");
    }
    else if (config_->topology_comparison_function_ == "Winding")
    {
      topology_comparison_.reset(new WindingAngle());
      ((WindingAngle *)topology_comparison_.get())->pass_threshold_ = config_->winding_pass_threshold_;
      LOG_VALUE("Topology Comparison", "Winding Angles");
    }
    else
    {
      topology_comparison_.reset(new Homology(config_->assume_constant_velocity_));
      LOG_VALUE("Topology Comparison", "Homology");
    }

    done_ = false;
  }

  /// 拷贝障碍数据和机器人初始速度、航向，在 k=0 投影起点。
  /// 在 k=N 逐个投影和复查目标，保留无碰撞项及原始代价，按代价升序排列后更新均匀采样范围。
  void PRM::LoadData(const std::vector<Obstacle> &obstacles, const std::vector<Halfspace> &static_obstacles, const Eigen::Vector2d &start, const double orientation,
                     const Eigen::Vector2d &velocity, const std::vector<Goal> &goals)
  {
    // 图的起点固定在 k=0，所有目标固定在 k=N。投影只调整位置，目标仍保留调用方给出的 cost。
    {
      PROFILE_SCOPE("Initializing Obstacles in Environment");
      PRM_LOG("Loading data into PRM...")

      /* Obstacles */
      environment_->SetPosition(start);
      PRM_LOG("Static obstacles size: " << static_obstacles.size());
      environment_->LoadObstacles(obstacles, static_obstacles);
      PRM_LOG("Obstacles loaded");
    }

    /* Start */
    orientation_ = orientation;
    start_velocity_ = velocity;

    SpaceTimePoint start_copy;
    start_copy.SetPos(start);
    start_copy.SetTime(0);

    if (SpaceTimePoint::numStates() == 3)
      start_copy(2) = orientation;

    environment_->ProjectToFreeSpace(start_copy, 0.1);

    start_ = start_copy.State();

    /* Goal */
    // Add goals that are collision free
    {
      PROFILE_SCOPE("Setting goals");
      PRM_LOG("Setting goals");
      goals_.clear();
      int goal_i = 0;
      for (auto &goal : goals)
      {

        SpaceTimePoint goal_copy(goal.pos, Config::N); // Copy

        environment_->ProjectToFreeSpace(goal_copy, 0.5); // Project the goal if it is in collision
        if (environment_->InCollision(goal_copy))
        {
          PRM_LOG("Rejecting a goal (it is in collision after projection).");
        }
        else
        {
          goals_.emplace_back(goal_copy.State(), goal.cost);
        }
        goal_i++;
      }
    }

    // 仅按目标自身代价升序，供可见目标扫描优先尝试。完整路径长度此时尚未生成。
    std::sort(goals_.begin(), goals_.end(), [&](const Goal goal_a, const Goal goal_b)
              { return goal_a.cost < goal_b.cost; });

    PRM_LOG(goals_.size() << " Collision-free goals were received");

    sampler_->SetRange(Eigen::Vector2d(start_(0), start_(1)), goals_);
  }

  /// 将参考样条、纵向参数区间和左右宽度交给 Sampler，后续 DrawSample 从这个走廊生成点。
  /// 目标集合仍由 LoadData 提供，走廊参数与目标节点分开保存。
  void PRM::SampleAlongReferencePath(std::shared_ptr<RosTools::Spline2D> reference_path,
                                     double cur_s, double max_s,
                                     double road_width_left, double road_width_right)
  {
    sampler_->SampleAlongReferencePath(reference_path, cur_s, max_s, road_width_left, road_width_right); // This enables sampling from the path
  }

  /// 清空本轮缓存与旧图，初始化起终点并批量采样。之后按样本序号逐个插点，检查有效性和剩余时间。
  /// 零 guard 且看不到目标时尝试加 guard。两个 guard 或一个 guard 加一个可用目标时尝试桥接和局部去重。
  /// 返回 PRM 所有的本轮图引用，其节点地址只在图未清空时有效。
  Graph &PRM::Update()
  {
    // 图、样本和拓扑缓存每帧重建。上一帧可复用的点由 previous_nodes_ 按值保存。
    // 计时覆盖新一帧的采样，但只有串行插点循环会检查截止时间，批量采样不会被提前中断。
    PROFILE_SCOPE("PRM::Update");
    PRM_LOG("PRM::Update")
    done_ = false;

    BENCHMARKERS.getBenchmarker("homotopy_comparison").reset();

    topology_comparison_->Clear();
    graph_->Clear();
    sampler_->Clear();

    RosTools::Timer prm_timer(config_->timeout_ / 1000.);
    prm_timer.start();

    graph_->Initialize(start_, goals_);

    SampleNewPoints(); // Draw random samples
    PRM_LOG("New candidate nodes ready. Inserting them into the Visibility-PRM graph");

    // Then add them to the graph
    for (int i = 0; i < config_->n_samples_; i++)
    {
      Sample &sample = sampler_->GetSample(i);

      if (!sample.success)
        continue;

      if (prm_timer.hasFinished()) // Timeout
      {
        // PRM_WARN("Timeout on PRM sampling (" << config_->timeout_ << "ms)");
        break;
      }

      bool sample_is_from_previous_iteration = i < (int)previous_nodes_.size();

      // Find the number of visible guards from this node
      std::vector<Node *> visible_guards;
      FindVisibleGuards(sample.point, visible_guards);

      // Find out if at least one goal is visible, if it is, save it
      Node *goal_node = nullptr;
      int goal_index = 0;
      for (size_t g = 0; g < graph_->goal_nodes_.size(); g++)
      {
        if (IsGoalVisible(sample.point, g))
        {
          goal_node = graph_->goal_nodes_[g];
          goal_index = g;
          break;
        }
      }

      bool goal_visible = goal_node != nullptr;

      if (goal_visible)
      {
        PRM_LOG(visible_guards.size() << " guards and a goal visible");
      }
      else
      {
        PRM_LOG(visible_guards.size() << " guards and no goals visible");
      }

      // 只接受三种可见性组合：(0 guard, 无 goal) 新建 guard；
      // (2 guard, 无 goal) 尝试连接两个 guard；(1 guard, 有 goal) 尝试连接该 guard 和一个目标。
      // 其他组合直接跳过。目标按当前 goal_nodes_ 顺序扫描，候选可见还需要通过局部路径检查。
      if (!goal_visible && visible_guards.size() == 0)
      {
        AddGuard(i, sample.point);
        continue;
      }
      else if (visible_guards.size() == 2 && !goal_visible)
      {
        AddSample(i, sample.point, visible_guards, sample_is_from_previous_iteration);
      }
      else if (goal_visible && visible_guards.size() == 1) // visible_goals.size() <= 1 && visible_goals.size() + visible_guards.size() == 2)
      {

        Node new_node = sample_is_from_previous_iteration ? Node(graph_->GetNodeID(), previous_nodes_[i])
                                                          : Node(graph_->GetNodeID(), sample.point, NodeType::CONNECTOR);

        Node *valid_goal = nullptr;
        int valid_goal_index = 0;
        for (size_t g = goal_index; g < graph_->goal_nodes_.size() && valid_goal == nullptr; g++)
        {
          if (g != goal_index && !IsGoalVisible(sample.point, g))
            continue;

          valid_goal = CheckGoalConnection(new_node, visible_guards[0], graph_->goal_nodes_[g]);
          valid_goal_index = g;
        }

        if (valid_goal == nullptr) // Add a connector if there was a valid goal
          continue;

        visible_guards.push_back(valid_goal);

        AddSample(i, sample.point, visible_guards, sample_is_from_previous_iteration); // single threaded

        // 仅交换相邻的同成本目标指针，让后续样本有机会先尝试另一个目标。
        // 这一步发生在 AddSample 返回后，交换与连接器是否最终入图无关。
        if (valid_goal_index == graph_->goal_nodes_.size() - 1)
          continue;

        if (Goal::FindGoalWithNode(goals_, graph_->goal_nodes_[valid_goal_index + 1]).cost == Goal::FindGoalWithNode(goals_, graph_->goal_nodes_[valid_goal_index]).cost)
        {
          // Swap the goals
          auto *temp = graph_->goal_nodes_[valid_goal_index];
          graph_->goal_nodes_[valid_goal_index] = graph_->goal_nodes_[valid_goal_index + 1];
          graph_->goal_nodes_[valid_goal_index + 1] = temp;
        }
      }
    }

    PRM_LOG("Visibility-PRM Graph Done.");

    done_ = true;
    return *graph_;
  }

  /// 用候选连接器在 guard 与 goal 之间构造三节点路径，并应用当前局部边及加速度约束。
  /// 合法时返回原 goal 指针供调用方提交，非法时返回 nullptr 以便继续试目标。
  Node *PRM::CheckGoalConnection(Node &new_node, Node *guard, Node *goal) const
  {
    // goal 对样本可见只是入选的前提。这里进一步检查 guard—样本—goal 的两条边和三点加速度。
    GeometricPath new_path({guard, &new_node, goal}); // Construct the path for this goal

    if (new_path.isValid(config_, start_velocity_, orientation_))
      return goal;

    return nullptr;
  }

  /// 并行生成 n_samples_ 个样本槽位，先抽样，再将前部槽位覆盖为上一轮可复用点。
  /// 点碰撞后尝试投影。复查失败就标记当前槽位无效，复用且有效时回写投影后的点供后续构图。
  void PRM::SampleNewPoints()
  {
    // 前 previous_nodes_.size() 个槽位优先复用旧点。每个槽位仍先调用 DrawSample，
    // 复用时再覆盖生成的位置；碰撞投影成功后也回写旧点，使后续构造使用同一位置。
// First sample all the points in parallel
#pragma omp parallel for num_threads(8)
    for (int i = 0; i < config_->n_samples_; i++)
    {
      bool sample_is_from_previous_iteration = i < (int)previous_nodes_.size(); // First resample previous nodes

      // Get a new sample (either from the previous iteration, or a new one)
      // Sample &sample = sample_is_from_previous_iteration ? prev_node : sampler_->SampleUniformly(i);
      Sample &sample = sampler_->DrawSample(i);

      if (sample_is_from_previous_iteration)
        sample.point = previous_nodes_[i].point_;

      if (environment_->InCollision(sample.point)) // Check if the sample is in collision
      {
        PRM_LOG("Sample was in collision. Projecting to free space");
        environment_->ProjectToFreeSpace(sample.point, 0.1);
        if (environment_->InCollision(sample.point))
          sample.success = false; // If that didn't work, then try another sample
      }

      if (sample.success)
      {
        if (sample_is_from_previous_iteration)
          previous_nodes_[i].point_ = sample.point; // Update the previous node's position if necessary (for construction later)
      }
    }
  }

  /// 用临时节点检查局部路径，随后将样本转成待插入的连接器。输入的 guards 含两个已可见端点。
  /// 仅与公共邻接连接器构成的路径逐条比较拓扑。首次等价时按 FirstPathIsBetter 决定替换或保留。
  /// 未命中等价邻居时新增双向邻接。同类项目的比较在第一个命中处结束。
  void PRM::AddSample(int i, SpaceTimePoint &sample, const std::vector<Node *> guards, bool sample_is_from_previous_iteration)
  {
    // 先验证端点—连接器—端点的临时路径，通过后才进行局部拓扑比较。
    // 两端可由两个 guard 或一个 guard 加一个 goal 构成，连接的实际顺序由时间索引决定。
    PRM_LOG("Guards: " << *guards[0] << " and " << *guards[1]);

    // if (!ConnectionIsValid(guards[0], guards[1], sample)) // Check if the proposed connection is valid
    Node temporary_node(-1e2, sample, NodeType::CONNECTOR);                     // temporary new node
    int g0_index = guards[0]->point_.Time() < guards[1]->point_.Time() ? 0 : 1; // Which guard is first
    int g1_index = g0_index == 0 ? 1 : 0;
    GeometricPath temporary_path({guards[g0_index], &temporary_node, guards[g1_index]});

    if (!temporary_path.isValid(config_, start_velocity_, orientation_)) // Check if the proposed connection is valid
      return;

    Node new_node = sample_is_from_previous_iteration
                        ? Node(graph_->GetNodeID(), previous_nodes_[i])
                        : Node(graph_->GetNodeID(), sample, NodeType::CONNECTOR);
    new_node.type_ = NodeType::CONNECTOR;

    std::vector<Node *> shared_neighbours;
    // 只比较两个端点已经共享的连接器。两个同成本或不同成本的 goal 仍然是独立图节点。
    shared_neighbours = graph_->GetSharedNeighbours(guards);
    PRM_LOG("Found " << shared_neighbours.size() << " shared neighbours");

    GeometricPath new_path, other_path;
    if (shared_neighbours.size() > 0)
      new_path = GeometricPath({guards[0], &new_node, guards[1]});

    bool path_is_distinct = true;
    for (auto &neighbour : shared_neighbours)
    {
      ROSTOOLS_ASSERT(neighbour->type_ == NodeType::CONNECTOR, "Shared neighbours should not be guards");
      other_path = GeometricPath({guards[0], neighbour, guards[1]});

      if (AreHomotopicEquivalent(new_path, other_path))
      {
        // 命中第一个等价邻居就停止。新路径胜出时改写两端的邻接入口，否则丢弃本次样本。
        // 比较依据见 FirstPathIsBetter，日志中的 faster 和长度差只用于显示。
        PRM_LOG("Segment of the new connector is homotopically equivalent to that of " << *neighbour);
        path_is_distinct = false;

        if (FirstPathIsBetter(new_path, other_path))
        {
          PRM_LOG("Replacing existing node " << *neighbour << "with faster node " << new_node
                                             << " (difference in length: " << other_path.Length3D() - new_path.Length3D() << " = "
                                             << other_path.Length3D() - new_path.Length3D() / other_path.Length3D() << "%)");
          ReplaceConnector(new_node, neighbour, guards);
        }
        else
        {
          PRM_LOG("Old path was shorter");
        }

        break; // 命中后结束局部比较，完整路径筛选会在 DFS 之后执行。
      }
    }

    if (path_is_distinct)
      AddNewConnector(new_node, guards);
  }

  /// 遍历整个图中未被替换且 ID 非负的节点，建立下一轮使用的 previous_nodes_。
  /// 对连接器在已保留完整路径中查找第一条包含它的路径，传给 PropagateNode 用作重采样依据。
  void PRM::PropagateGraph(const std::vector<GeometricPath> &paths)
  {
    // 遍历整个图，保留未替换且 ID 非负的节点。筛选后的完整路径只用于查找连接器的重采样轨迹。
    previous_nodes_.clear();
    for (auto &node : graph_->nodes_)
    {
      if (node.replaced_ || node.id_ < 0) // Do not consider replaced nodes or the start/goal
        continue;

      const GeometricPath *node_path = nullptr; // To which path does this node belong
      if (node.type_ == NodeType::CONNECTOR)    // For all connectors
      {
        for (size_t p = 0; p < paths.size(); p++)
        {
          if (paths[p].ContainsNode(node))
          {
            node_path = &(paths[p]);
            break;
          }
        }
      }

      PropagateNode(node, node_path);
    }
    do_not_propagate_nodes_ = false;
  }

  /// 按值保存单个节点。启用动态传播时将时间索引减去 CONTROL_DT/DT，对落到 k<1 的点作类型相关处理。
  /// 有归属路径的连接器沿路径求新位置，过期 guard 从保存列表移除，无归属路径的连接器保留时间平移结果。
  void PRM::PropagateNode(const Node &node, const GeometricPath *path)
  {
    // 先复制节点，再根据开关决定是否平移时间窗。关掉动态传播仍会复用节点的原位置与时间。
    // 滑到 k<1 的 guard 被移除；有路径的 connector 重采样，无路径的 connector 保留平移后的值。
    previous_nodes_.push_back(node); // Copy the given node to save it (by value, because the graph will be reset)

    if (!config_->dynamically_propagate_nodes_) // Setting must be enabled in general
      return;

    if (do_not_propagate_nodes_) // This setting can be enabled externally to stop node propagation for one iteration
      return;

    auto &propagated_node = previous_nodes_.back();

    // Then, we would like to propagate this node on its path so that it remains on the path at the same point in time
    // (next iteration) All our current nodes will be the same nodes in the next time step, but one step earlier in time

    propagated_node.point_.Time() = node.point_.Time() - (Config::CONTROL_DT / Config::DT); // Drop by however much discrete steps we
                                                                                            // are moving in one control iteration

    // If a node hits the floor when it belongs to a path, then we should resample to ensure that the path remains valid
    if (propagated_node.point_.Time() < 1)
    {
      if (propagated_node.type_ == NodeType::CONNECTOR && path != nullptr) // Resample connectors
      {

        int first_node_id = 2; // Cannot be the start, cannot be the first connector
        auto *next_node = path->GetConnections()[0]->getEnd();

        // 这里用时间量构造归一化参数，GeometricPath::operator() 实际按平面弧长比例求值。
        propagated_node.point_ = (*path)((0.5 * (next_node->point_.Time() + node.point_.Time())) /
                                         (path->EndTimeIndex() - path->StartTimeIndex()));
      }
      else
      {
        if (propagated_node.type_ != NodeType::CONNECTOR)
          previous_nodes_.pop_back(); // Do not resample GUARDS when they time-out
      }
    }
  }

  /// 从当前图按下标读取目标节点，返回样本与该目标在 Environment 中的时空直线可见性。
  /// 下标须有效，速度和加速度门槛随后由 CheckGoalConnection 检查。
  bool PRM::IsGoalVisible(SpaceTimePoint sample, int goal_index) const
  {
    Node *goal_node = graph_->goal_nodes_[goal_index];
    return environment_->IsVisible(sample, goal_node->point_);
  }
  // SpaceTimePoint PRM::SampleUniformly3DReferencePath()
  // {
  //   if (reference_path_ == nullptr)
  //   {
  //     LOG_WARN("Reference path not supplied for sampling");
  //     return SampleUniformly3D();
  //   }
  //   double s = min_s_ + random_generator_.Double() * range_s_;
  //   double y_dev = min_lat_ + random_generator_.Double() * range_lat_;

  //   Eigen::Vector2d point = reference_path_->getPoint(s) + reference_path_->getOrthogonal(s) * y_dev;

  //   return SpaceTimePoint(point(0), point(1), random_generator_.Int(Config::N - 2) + 1);
  // }

  /// 扫描图中类型为 GUARD 的节点，并将与 sample 时空连线畅通的节点指针追加到输出向量。
  /// 起始点也参与检查，调用方负责准备向量并另外检查目标可见性。
  void PRM::FindVisibleGuards(SpaceTimePoint sample, std::vector<Node *> &visible_guards)
  {
    // 起点也属于 GUARD。GOAL 由 IsGoalVisible 单独扫描，CONNECTOR 不参与可见 guard 计数。
    for (Node &node : graph_->nodes_)
    {
      if (node.type_ == NodeType::GUARD)
      {
        if (environment_->IsVisible(sample, node.point_))
          visible_guards.push_back(&node);
      }
    }
  }

  /// 复制候选入图并连接两个端点，然后分别更新两端的邻接入口。
  /// Node::ReplaceNeighbour 按旧连接器 ID 查找并标记 replaced_，旧节点仍活到本轮图清空。
  void PRM::ReplaceConnector(Node &new_node, Node *neighbour, const std::vector<Node *> &visible_guards)
  {
    // 从两个公共端点进入旧连接器的引用都会被改写。旧节点留在图的 list 中并标记 replaced_。
    // Add the new node to the graph (note that we are keeping the old one around, but setting its "replaced" flag to true)
    Node *new_node_ptr = graph_->AddNode(new_node);

    // Set its neighbours
    new_node_ptr->neighbours_.push_back(visible_guards[0]);
    new_node_ptr->neighbours_.push_back(visible_guards[1]);

    // replace the neighbours of the guards with the new node
    visible_guards[0]->ReplaceNeighbour(neighbour, new_node_ptr);
    visible_guards[1]->ReplaceNeighbour(neighbour, new_node_ptr);
  }

  /// 将新候选复制进图，用两个端点设置连接器的邻接表，同时把连接器追加到两端的邻接表。
  /// 边以双向节点引用保存，搜索时再依据时间限制遍历方向。
  void PRM::AddNewConnector(Node &new_node, const std::vector<Node *> &visible_guards)
  {
    // 两端与连接器互存指针。搜索时再按时间索引限制遍历方向。
    Node *new_node_ptr = graph_->AddNode(new_node); // We add the new node

    // Set its neighbours
    new_node_ptr->neighbours_.push_back(visible_guards[0]);
    new_node_ptr->neighbours_.push_back(visible_guards[1]);

    // Add the new node to the neighbours of the visible guards
    visible_guards[0]->neighbours_.push_back(new_node_ptr);
    visible_guards[1]->neighbours_.push_back(new_node_ptr);
  }

  /// 用样本编号和时空位置构造无邻居的 guard。以 0.1 的附加点碰撞裕量复查，通过才写入图。
  void PRM::AddGuard(int i, SpaceTimePoint &sample)
  {
    // guard 比初次采样检查多一道绝对距离裕量，动态障碍碰撞半径为 radius + 0.1。
    Node new_guard(i, sample, NodeType::GUARD); // Define the new node

    /* There is space here to check if this guard has some favourable properties */
    if (environment_->InCollision(sample, 0.1))
      return;

    PRM_LOG("Adding new guard");
    graph_->AddNode(new_guard); // Add the new guard
  }

  /// 使用同一个本轮环境和配置选中的比较器判定两条路径是否等价。
  /// 返回比较器的布尔结果，并通过 homotopy_comparison 计时器累计比较成本。
  bool PRM::AreHomotopicEquivalent(const GeometricPath &a, const GeometricPath &b)
  {
    // 三个阶段统一经过此入口。比较使用本帧 Environment，计时器记录比较器调用耗时。
    BENCHMARKERS.getBenchmarker("homotopy_comparison").start();
    bool homology_result = topology_comparison_->AreEquivalent(a, b, *environment_);
    BENCHMARKERS.getBenchmarker("homotopy_comparison").stop();

    return homology_result;
  }

  /// 将比较器按 Homology 实例使用并返回两条路径的连续 H 差异代价。
  /// 该入口的前提是 PRM 已初始化为 Homology。输出路径的几何数据通过参数传入。
  double PRM::GetHomotopicCost(const GeometricPath &a, const GeometricPath &b)
  {
    // 该接口直接调用 Homology 的连续差异代价，要求当前比较器实例为 Homology。
    // debug_benchmarker_->start();
    double homology_cost = reinterpret_cast<Homology *>(topology_comparison_.get())->GetCost(a, b, *environment_);
    // debug_benchmarker_->stop();

    return homology_cost;
  }

  /// 兼容接口，直接返回当前比较器的 LeftPassingVector。
  /// 实际含义及长度由比较器实现决定，Homology 当前返回与动态障碍数量相同的全 false 向量。
  std::vector<bool> PRM::PassesRight(const GeometricPath &path)
  {
    // debug_benchmarker_->start();
    std::vector<bool> h = topology_comparison_->LeftPassingVector(path, *environment_);
    // debug_benchmarker_->stop();

    return h;
  }

  /// 把几何路径与当前环境传给比较器的 LeftPassingVector，并原样返回结果。
  /// 基类缺省为空向量，当前 Homology 实现提供同障碍数量的占位结果。
  std::vector<bool> PRM::GetLeftPassingVector(const GeometricPath &path)
  {
    return topology_comparison_->LeftPassingVector(path, *environment_);
  }

  /// 用于两个已判等价的局部连接。若两末点均为 GOAL 且代价不同，选择目标代价较小者。
  /// 其他情况比较 Length3D 除以端点平面距离再减一，只有第一条的值严格更小才返回 true。
  bool PRM::FirstPathIsBetter(const GeometricPath &first_path, const GeometricPath &second_path)
  {
    // 两条路径都以 goal 结束且成本有差异时，低成本优先。其余情况取更小的
    // Length3D / 首末平面直线距离 - 1。严格小于才替换，分数相同保留旧连接器。
    double goal_1_cost, goal_2_cost;
    if (first_path.GetEnd()->type_ == NodeType::GOAL && second_path.GetEnd()->type_ == NodeType::GOAL)
    {
      // Bit annoying: Find which goals they are to find the associated costs
      goal_1_cost = Goal::FindGoalWithNode(goals_, first_path.GetEnd()).cost;
      goal_2_cost = Goal::FindGoalWithNode(goals_, second_path.GetEnd()).cost;

      if (goal_1_cost != goal_2_cost)
        return goal_1_cost < goal_2_cost; // Is the goal better?
    }

    return first_path.RelativeSmoothness() < second_path.RelativeSmoothness();
  }

  /// 将 PRM 标成未完成、递增参数中的种子，调用 Sampler::Reset 重设随机序列，并清除可复用节点。
  /// 后续 Update 会重新初始化图和拓扑缓存。
  void PRM::Reset()
  {
    PRM_LOG("Reset()");

    done_ = false;
    config_->seed_ += 1; // Keep the randomizer consistent for every experiment
    sampler_->Reset();

    previous_nodes_.clear(); // Forget nodes
  }

  /// 先发布可视化图，再由 Sampler 按设置发布样本。visualize_homology_ 启用时委托比较器绘制其调试图层。
  void PRM::Visualize()
  {
    VisualizeGraph();

    sampler_->Visualize();

    if (config_->visualize_homology_)
      topology_comparison_->Visualize(*environment_);
  }

  /// 将起终点、guard 和在用连接器映射到 (x,y,t)，按节点类型和类别索引生成点、边及文字标记。
  /// 边从 guard 或 goal 的邻接表绘制，跳过已替换连接器，最后分别发布图、起终点和段编号。
  void PRM::VisualizeGraph()
  {
    // NODES IN THE GRAPH - COLORED BY PATH / TYPE
    double sphere_size = 0.15;
    auto &graph_visuals = VISUALS.getPublisher("guidance_planner/graph");
    auto &sphere = graph_visuals.getNewPointMarker("SPHERE");
    sphere.setScale(sphere_size, sphere_size, sphere_size);

    auto &edge = graph_visuals.getNewLine();
    edge.setScale(0.05, 0.05);
    edge.setColor(0., 0., 0., 1.);

    auto &start_goal_visuals = VISUALS.getPublisher("guidance_planner/start_and_goals");
    auto &goal_start_sphere = start_goal_visuals.getNewPointMarker("SPHERE");
    goal_start_sphere.setScale(sphere_size, sphere_size, sphere_size);

    auto &segments_visuals = VISUALS.getPublisher("guidance_planner/segments");
    auto &segment_text = segments_visuals.getNewTextMarker();
    segment_text.setScale(1.0);

    int num_guards = 0;
    int num_connectors = 0;
    for (auto &node : graph_->nodes_)
    {
      ROSTOOLS_ASSERT(node.type_ != NodeType::NONE, "Node type needs to be defined for all nodes.");
      if (node.type_ == NodeType::GUARD || node.type_ == NodeType::GOAL)
      {
        num_guards++;
        if (node.id_ < 0)
        {
          goal_start_sphere.setColor(249. / 256., 142. / 256., 9. / 256., 1.); // Start & End coloring
          goal_start_sphere.addPointMarker(node.point_.MapToTime());
        }
        else
        {
          sphere.setColor(249. / 256., 142. / 256., 9. / 256., 1.); // Guard coloring
          sphere.addPointMarker(node.point_.MapToTime());
        }
      }
      else
      {
        num_connectors++;

        // Any connector that was not replaced
        if (!node.replaced_)
        {
          if (node.belongs_to_path_ >= 0)
            sphere.setColorInt(node.belongs_to_path_, config_->n_paths_);
          else
            sphere.setColor(0.2, 0.2, 0.2, 1.0);

          Eigen::Vector3d node_pose = node.point_.MapToTime();
          sphere.addPointMarker(node_pose);

          if (node.belongs_to_path_ >= 0)
          {
            segment_text.setText(std::to_string(node.belongs_to_path_));
            segment_text.setColorInt(node.belongs_to_path_, 20);
            segment_text.addPointMarker(node_pose + Eigen::Vector3d(0., 0.5, 0.5));
          }
        }
      }

      if (node.type_ == NodeType::GUARD || node.type_ == NodeType::GOAL) // Guards have the correct set of neighbours
      {
        for (auto &neighbour : node.neighbours_)
        {
          if (!neighbour->replaced_)
            edge.addLine(node.point_.MapToTime(), neighbour->point_.MapToTime());
        }
      }
    }

    graph_visuals.publish();
    start_goal_visuals.publish();
    segments_visuals.publish();
  }

  /// 将本轮 homotopy_comparison 计时器累计的比较耗时写入 DataSaver，用于分析建图与筛选开销。
  void PRM::saveData(RosTools::DataSaver &data_saver)
  {
    data_saver.AddData("homotopy_comparison_runtime", BENCHMARKERS.getBenchmarker("homotopy_comparison").getTotalDuration());
  }

} // namespace GuidancePlanner

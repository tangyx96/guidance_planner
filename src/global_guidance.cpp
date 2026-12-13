#include "guidance_planner/global_guidance.h"

#include <guidance_planner/config.h>

#include <guidance_planner/cubic_spline.h>

#include <guidance_planner/graph.h>

#include <guidance_planner/utils.h>
#include <guidance_planner/types/paths.h>

#include <ros_tools/profiling.h>
#include <ros_tools/data_saver.h>
#include <ros_tools/visuals.h>
#include <ros_tools/logging.h>

#include <omp.h>

namespace GuidancePlanner
{
  /// 将一条已筛选的几何路径和对应的样条封装成输出项。几何节点按值保存，连接器 ID 按阈值加偏移。
  /// 初始化类别、颜色和历史选中标记，类别归属由 IdentifyPreviousHomologies 在封装后填写。
  GlobalGuidance::OutputTrajectory::OutputTrajectory(const GeometricPath &_path, const CubicSpline3D &_spline)
  {
    // 保存节点副本供图重建后使用。复制的 CONNECTOR ID 加偏移，以区分本帧图重新分配的 ID。
    path = StandaloneGeometricPath(_path);
    for (auto &node : path.saved_nodes_)
    {
      if (node.type_ == NodeType::CONNECTOR && node.id_ < 1e4)
        node.id_ += 1e4;
    }

    spline = _spline;

    topology_class = -1;
    previously_selected_ = false;
    color_ = -1;
  }

  /// 从已有输出复制节点容器、样条、类别、颜色和选中标记。样条的内部共享指针按其复制规则传递。
  /// 已偏移的连接器 ID 保持原值。此构造函数未为 is_new_topology_ 赋值。
  GlobalGuidance::OutputTrajectory::OutputTrajectory(const GlobalGuidance::OutputTrajectory &other)
  {
    path = StandaloneGeometricPath(other.path);
    for (auto &node : path.saved_nodes_)
    {
      if (node.type_ == NodeType::CONNECTOR && node.id_ < 1e4)
        node.id_ += 1e4;
    }

    spline = other.spline;
    topology_class = other.topology_class;
    previously_selected_ = other.previously_selected_;
    color_ = other.color_;
  }

  /// 为读取越界时构造备用输出。几何路径从 start 沿 x 正向取三点，时刻取 0、N/2 和 N。
  /// 样条由 CubicSpline3D::Empty 单独生成。返回静态所有者中的引用，再次调用会替换该对象。
  GlobalGuidance::OutputTrajectory &GlobalGuidance::OutputTrajectory::Empty(const SpaceTimePoint::TVector &start, Config *config)
  {
    static std::unique_ptr<OutputTrajectory> empty_trajectory;

    // Make an explicit path in the x direction
    SpaceTimePoint::TVector mid = start;
    mid(0) += 10;

    SpaceTimePoint::TVector end = start;
    end(0) += 20;

    StandaloneGeometricPath path({
        Node(1e5, SpaceTimePoint(start, 0), NodeType::GUARD),
        Node(1e5 + 1, SpaceTimePoint(mid, Config::N / 2), NodeType::GUARD),
        Node(1e5 + 2, SpaceTimePoint(end, Config::N), NodeType::GUARD),
    });

    empty_trajectory.reset(new OutputTrajectory(path, CubicSpline3D::Empty(start, config)));
    return *empty_trajectory;
  }

  /// 通过成员析构释放配置、图组件与输出容器。函数体中仅保留已注释的 profiler 收尾调用。
  GlobalGuidance::~GlobalGuidance()
  {
    /** @todo Fix profiler */
    // RosTools::Instrumentor::Get().EndSession();
  }

  /// 读取参数并初始化 PRM、动态配置对象、颜色池和零初速度，再通过 Reset 建立初始状态。
  /// 最后设置进程级 GSL 错误回调，使后续积分错误可由 Update 的异常分支处理。
  GlobalGuidance::GlobalGuidance()
  {
    LOG_INFO("Initializing Guidance Planner");
    config_ = std::make_shared<Config>();

    prm_.Init(config_.get());

    // learning_guidance_.Init(nh_);

    reconfigure_ = std::make_unique<Reconfigure>(config_);

    start_velocity_ = Eigen::Vector2d(0., 0.);
    color_manager_.reset(new ColorManager(config_->n_paths_));

    Reset();
    gsl_set_error_handler(&IntegrationExceptionHandler);
  }

  /// 拷贝动态预测和静态半空间，以本次载入的数据供下一次 Update 使用。
  /// 短预测用末两项的位置差外推到 N+1 项，外推要求至少已有两项。保留超过时域长度的输入序列。
  void GlobalGuidance::LoadObstacles(const std::vector<Obstacle> &obstacles, const std::vector<Halfspace> &static_obstacles)
  {
    // positions_[0] 是当前时刻，positions_[1..N] 是预测。短序列用最后一次位移外推，
    // 因此进入补齐分支至少需要已有两个预测位置。长序列原样保留。

    obstacles_ = obstacles;

    // Make sure the time horizon of the obstacles matches the setting
    for (auto &obstacle : obstacles_)
    {
      if ((int)obstacle.positions_.size() < Config::N + 1)
      {
        // Extend with constant velocity
        Eigen::Vector2d last_vel = obstacle.positions_.back() - obstacle.positions_[obstacle.positions_.size() - 2];
        for (int i = obstacle.positions_.size(); i < Config::N + 1; i++)
        {
          obstacle.positions_.push_back(obstacle.positions_.back() + last_vel);
        }
      }
    }

    static_obstacles_ = static_obstacles;
    // if (config_->use_learning)
    //   learning_guidance_.LoadObstacles(obstacles, static_obstacles);
  }

  /// 用调用方提供的半空间向量整体替换静态障碍。只更新静态数据，动态预测继续由 LoadObstacles 提供。
  void GlobalGuidance::LoadStaticObstacles(const std::vector<Halfspace> &static_obstacles)
  {
    static_obstacles_ = static_obstacles;
  }

  /// 接收道路总宽度，按左右各一半转发给非对称宽度重载。此入口只绑定采样走廊，目标可另由 SetGoals 提供。
  void GlobalGuidance::SampleAlongReferencePath(double spline_start,
                                                const std::shared_ptr<RosTools::Spline2D> &reference_path,
                                                double road_width)
  {
    SampleAlongReferencePath(spline_start, reference_path, road_width / 2., road_width / 2.);
  }

  /// 以 spline_start 为纵向起点，以 N*DT*reference_velocity_ 为纵向范围，向 PRM 传入参考线及左右宽度。
  /// 采样器保存参考线共享指针和区间参数，生成目标及设置 goals_set_ 的职责由其他入口处理。
  void GlobalGuidance::SampleAlongReferencePath(double spline_start,
                                                const std::shared_ptr<RosTools::Spline2D> &reference_path,
                                                double road_width_left, double road_width_right)
  {
    double s_best = spline_start + Config::DT * (double)Config::N * config_->reference_velocity_;

    prm_.SampleAlongReferencePath(reference_path, spline_start, s_best, road_width_left, road_width_right);
  }

  /// 将总宽度均分成左右半宽，再调用走廊目标网格的完整重载。
  void GlobalGuidance::LoadReferencePath(double spline_start, std::shared_ptr<RosTools::Spline2D> reference_path, double road_width)
  {
    LoadReferencePath(spline_start, reference_path, road_width / 2., road_width / 2.);
  }

  /**
   * @brief 以参考线为基准生成多个候选终点，并把 PRM 采样切换到该参考线的走廊。
   * @param spline_start 起始位置在参考样条上的参数 s，通常是当前机器人位置投影到参考线后对应的距离参数。
   * @param reference_path 用于获取平面位置、切向和航向的二维样条，也会交给采样器使用。
   * @param road_width_left 参考线左侧的宽度，单位为米。
   * @param road_width_right 参考线右侧的宽度，单位为米。
   *
   * 设 L 为纵向行数、V 为横向列数。在未来预测时长 N*DT 内按参考速度前进，
   * 得到末行参数 s_best = spline_start + N*DT*reference_velocity_。
   * 在首末行之间均分 L-1 段。首行只取横向中列，其余每行取 V 列，共生成 1+(L-1)*V 个候选。
   * 每个候选只记录目标状态和代价。PRM::LoadData 随后统一在 k=N 投影和检查这些目标。
   *
   * 调用此函数会替换 goals_、设置 goals_set_ 并更新 orientation_。start_ 和 start_velocity_ 由 SetStart 提供。
   * @pre 本轮尚未调用 SetGoals 或 LoadReferencePath。纵向行数至少为 2，横向列数为正奇数，纵向间距大于 0.05。
   * @pre reference_path 非空，且调用方为所查询的区间提供有效的参考线位置和切向。
   */
  void GlobalGuidance::LoadReferencePath(double spline_start, std::shared_ptr<RosTools::Spline2D> reference_path,
                                         double road_width_left, double road_width_right)
  {
    PRM_LOG("Global Guidance: Loading Reference Path and Setting Goal Locations");

    // 同一轮只能从显式目标和参考线网格中选一种来源。Update 开始时会清除目标设置标记。
    ROSTOOLS_ASSERT(!goals_set_, "Please set the goals via SetGoals or LoadReferencePath, but not both!");
    goals_set_ = true;

    // 用参考线在 spline_start 处的切向角更新规划朝向。它会影响启用后的前向连接检查。
    // SetStart 已经算出的平面初速向量在此处保持原值。
    orientation_ = reference_path->getPathAngle(spline_start);

    // grid_long 决定纵向截面的数量，grid_vert 决定每个完整截面上的横向列数。
    // 奇数列让索引可写作 j=-floor(V/2), ..., 0, ..., floor(V/2)，其中 j=0 是走廊中列。
    int grid_long = config_->longitudinal_goals_;
    int grid_vert = config_->vertical_goals_;

    ROSTOOLS_ASSERT((grid_vert % 2) == 1, "Number of vertical grid points should be odd!");
    ROSTOOLS_ASSERT(grid_long >= 2, "There should be at least three longitudinal goals (start, end)");
    int vert_start = std::floor((double)grid_vert / 2.);

    // 以 N*DT 秒为预测窗，用参考速度估计期望推进量。所有行都包含在 [s_start,s_best] 内。
    // s_step 为相邻目标行的纵向参数间距。检查间距可以排除参考速度过低或行数过密的配置。
    double s_start = spline_start;
    double s_best = s_start + Config::DT * (double)Config::N * config_->reference_velocity_;
    double s_range = s_best - s_start;
    double s_step = s_range / (grid_long - 1);
    ROSTOOLS_ASSERT(s_step > 0.05, "Goals should have some spacing between them (Config::reference_velocity_ should not be zero)");

    // 目标坐标使用左法向为正。负边界位于 -road_width_right，正边界位于 road_width_left。
    // -offset = (road_width_left-road_width_right)/2 是走廊的横向中点，等宽时为零。
    // V>1 时用 V-1 个等长间隔铺满整个截面。V=1 时唯一候选就落在走廊中点。
    // 例如左宽 3 米、右宽 1 米、V=3 时，j=-1、0、1 对应 -1、1、3 米的法向偏移。
    double width = road_width_left + road_width_right;
    double offset = -road_width_left + width / 2.;
    double v_step = grid_vert > 1 ? width / ((double)(grid_vert - 1)) : 0.;

    // Eigen::Vector2d orth = reference_path->getOrthogonal(s_start).normalized();
    // 当前把额外横向平移设为零。原注释里的投影表达式可按机器人相对参考线的偏移移动整组目标。
    double current_v_offset = 0.; // orth.transpose() * (reference_path->getPoint(s_start) - start_);

    goals_.clear();
    // goal_costs_.clear(); // Better goals have a lower score
    for (int i = 0; i < grid_long; i++)
    {
      // 第 i 行取 s_start+i*s_step。首行位于 s_start，末行位于期望推进后的 s_best。
      double s = grid_long > 1 ? s_start + (double)i * s_step : s_best;

      // 代价按网格索引计分。末行纵向代价为零，向起点每退一行增加 2 分。
      // 靠近起点的行提供较短推进距离的候选，可在末行目标难以到达时参加后续搜索。
      double long_cost = std::abs((grid_long - 1) - i) * 2.;

      // 用 P(s) 作为该行的参考线位置。先计算单位切向 (tx,ty)，再逆时针旋转 90° 得到左法向 (-ty,tx)。
      // angle 保存参考线切向航向，供包含航向分量的目标状态使用。
      Eigen::Vector2d line_point = reference_path->getPoint(s);
      Eigen::Vector2d normal = reference_path->getVelocity(s).normalized();
      double angle = reference_path->getPathAngle(s);

      normal = Eigen::Vector2d(-normal(1), normal(0));

      // 各列沿当行左法向排布。首行只保留 j=0，左右不等宽时它位于走廊中点，通常偏离参考线。
      for (int j = -vert_start; j < -vert_start + grid_vert; j++)
      {
        if (i == 0 && j != 0)
          continue;

        // 每离开中列一格增加 1 分。总代价为 2*(L-1-i)+abs(j)，因此末行中列代价为零。
        double lat_cost = std::abs(j) * 1.;
        double cost = long_cost + lat_cost;

        // 把标量偏移映射回全局坐标。参考线弯曲时，各行的法向会随 s 改变。
        Eigen::Vector2d res = line_point + normal * (current_v_offset - offset + ((double)j) * v_step);
        SpaceTimePoint::TVector result;

        // 常用二维状态只保存 (x,y)。三状态配置额外保存该位置对应的参考线切向航向。
        // 每个目标在 Update 时统一放到预测末步 k=N，纵向行索引 i 不参与分配时间。
        result(0) = res(0);
        result(1) = res(1);
        if (SpaceTimePoint::numStates() == 3)
          result(2) = angle;

        goals_.emplace_back(result, cost);
      }
    }

    // 目标已经离散铺好。这里把同一参考线、纵向区间和宽度传给采样器，使中间图节点从连续走廊抽样。
    // 采样在随后 PRM::Update 中执行，与目标点的离散行列索引独立。
    prm_.SampleAlongReferencePath(reference_path, s_start, s_best, road_width_left, road_width_right);
  }

  /// 拷贝显式目标及各自的代价，标记本轮目标已设置。
  /// 连续设置会触发断言。Update 开始时重置该标记，PRM 载入数据时负责投影、过滤和排序。
  void GlobalGuidance::SetGoals(const std::vector<Goal> &goals)
  {
    ROSTOOLS_ASSERT(!goals_set_, "Please set the goals via SetGoals or LoadReferencePath, but not both!"); // Goals should be set either by SetGoals or by LoadReferencePath, not both!
    goals_set_ = true;
    goals_ = goals;
  }

  /// 保存机器人当前平面位置和航向，将标量速度分解为沿航向的二维向量。
  /// 初速度供起点局部加速度检查和输出样条边界使用，投影后的起点由 PRM::LoadData 确定。
  void GlobalGuidance::SetStart(const Eigen::Vector2d &start, const double orientation, const double velocity)
  {
    start_ = start;
    orientation_ = orientation;
    start_velocity_ = Eigen::Vector2d(velocity * std::cos(orientation), velocity * std::sin(orientation));

    // if (config_->use_learning)
    //   learning_guidance_.SetStart(start, orientation, velocity);
  }

  /// 执行一轮规划并用结果替换当前输出。装载输入后重建 PRM，按目标并行 DFS，再排序、全局去重。
  /// 传播图节点后为入选路径拟合和可选优化样条，用历史路径匹配类别，按当前序列保留首项为默认选择。
  /// 返回 true 表示已形成输出。零候选时清空历史与选择状态，积分异常分支清空几何路径和样条后返回 false。
  bool GlobalGuidance::Update()
  {
    // 单帧主流程：重建时空 PRM、按目标枚举路径、按成本排序并去重、拟合样条、匹配历史类别。
    // GraphSearch 的每目标路径限额和 KeepTopologyDistinctPaths 的全局输出限额共用 n_paths_。
    try
    {
      PROFILE_SCOPE("GlobalGuidance::Update");
      PRM_LOG("GlobalGuidance::Update")
      auto &guidance_benchmarker = BENCHMARKERS.getBenchmarker("Guidance Planner");
      auto &prm_benchmarker = BENCHMARKERS.getBenchmarker("PRM");
      auto &processing_benchmarker = BENCHMARKERS.getBenchmarker("processing");

      guidance_benchmarker.start();

      paths_.clear();
      splines_.clear();

      outputs_.clear();
      learning_outputs_.clear();
      heuristic_outputs_.clear();

      no_message_sent_yet_ = true;
      goals_set_ = false;

      /* Verify validity of input data */
      for (auto &obstacle : obstacles_) // Dynamic obstacles
        ROSTOOLS_ASSERT((int)obstacle.positions_.size() >= Config::N + 1, "Obstacles should have their predictions populated from 0-N");

      PRM_LOG("======== Visibility-PRM ==========");

      prm_benchmarker.start();
      prm_.LoadData(obstacles_, static_obstacles_, start_, orientation_, start_velocity_, goals_);
      Graph &graph = prm_.Update(); // Construct a graph using visibility PRM
      prm_benchmarker.stop();

      PRM_LOG("======== Depth First Path Search ==========");
      processing_benchmarker.start();
      {
        PROFILE_SCOPE("Path Search");

        std::vector<std::vector<GeometricPath>> cur_paths; // Collect each set of paths (per goal) here MAKE PREALLOCATED!
        cur_paths.resize(graph.goal_nodes_.size());

        // Search for n_paths to each goal
#pragma omp parallel for num_threads(8)
        for (size_t g = 0; g < graph.goal_nodes_.size(); g++)
        {
          std::vector<Node *> L = {graph.start_node_};

          graph_search_.Search(graph, config_->n_paths_, L, cur_paths[g], graph.goal_nodes_[g]); // Find paths via a graph-search
        }

        // 每个目标有独立的候选容器，搜索结束后按 goal_nodes_ 的当前顺序汇总。
        for (auto &cur_path : cur_paths)
        {
          for (auto &path : cur_path)
            paths_.emplace_back(path);
        }

        // If there are no paths - WARN
        if (paths_.size() == 0 && config_->n_paths_ != 0)
        {
          PRM_LOG("Guidance failed to find a path from the robot position to the goal (using last path)");
        }
      }

      PRM_LOG("======== Filter And Select ==========");
      {
        PROFILE_SCOPE("Path Filtering");

        /* Sort the paths on performance */
        std::sort(paths_.begin(), paths_.end(),
                  // 比较器按完整路径的标量代价升序排列，等分项没有额外规则。
                  [&](const GeometricPath &a, const GeometricPath &b)
                  { return PathSelectionCost(a) < PathSelectionCost(b); });

        // 贪心保留排序靠前的代表。筛选阶段只做拓扑比较，局部可行性已在建图时处理。
        KeepTopologyDistinctPaths(paths_);

        // Print all paths
        PRM_LOG("Paths:");
        for (auto &path : paths_)
        {
          PRM_LOG("\t" << path << "\b");
          (void)path;
        }
        /** Propagate nodes in the graph to the next iteration */
        prm_.PropagateGraph(paths_);
      }

      if (paths_.size() == 0) // Stop here if no paths were found
      {
        // 即使前面的日志提到上一条路径，此分支也会清空历史输出和选中状态，并返回失败。
        guidance_benchmarker.stop();
        processing_benchmarker.stop();

        // There are no outputs
        outputs_.clear();
        previous_outputs_.clear();
        selected_id_ = -1;

        return false;
      }

      // 只为已保留的几何路径拟合样条，后续类别匹配仍使用几何路径。
      PRM_LOG("======== Cubic Splines ==========");
      {
        PROFILE_SCOPE("Cubic Splines");

        for (size_t i = 0; i < paths_.size(); i++)
        {
          auto &path = paths_[i];
          splines_.emplace_back(path, config_.get(), start_velocity_); // Fit Cubic-Splines for each path
          if (config_->optimize_splines_)
            splines_.back().Optimize(obstacles_);
        }
      }

      PRM_LOG("======== Identify ==========");
      {
        PROFILE_SCOPE("Identify");
        outputs_.clear();
        for (size_t i = 0; i < paths_.size(); i++)
          outputs_.emplace_back(paths_[i], splines_[i]);

        color_manager_->Reset(config_->n_paths_);
        IdentifyPreviousHomologies(outputs_); // Find out which of the previous homology classes were preserved
      }

      PRM_LOG("======== Output Selection ==========");
      {
        heuristic_outputs_ = outputs_;
        learning_outputs_ = outputs_;

        // Order the outputs based on some decision making procedure
        // if (!config_->use_learning)
        //   OrderOutputByHeuristic(heuristic_outputs_);
        // else
        //   OrderOutputByLearning(learning_outputs_);

        // outputs_ = config_->use_learning ? learning_outputs_ : heuristic_outputs_;

        // 两套输出排序的调用均处于注释中。默认直接选全路径排序和去重后留下的第一个输出。
        auto &best_output = outputs_[0];
        selected_id_ = 0;
        if (best_output.previously_selected_)
        {
          PRM_LOG("Selected the same trajectory as last iteration with ID: " << outputs_[selected_id_].topology_class);
        }
        else
        {
          PRM_LOG("Selected a new trajectory with ID: " << outputs_[selected_id_].topology_class);
        }

        previous_outputs_.clear();
        if (config_->track_selected_homology_only_) // Cheaper and should be used when using the first output always
        {
          previous_outputs_.emplace_back(outputs_[0]);
          previous_outputs_[0].previously_selected_ = true;
        }
        else
        {
          for (size_t o = 0; o < outputs_.size(); o++)
          {
            previous_outputs_.emplace_back(outputs_[o]);
            previous_outputs_.back().previously_selected_ = false; // None were selected
          }
          previous_outputs_[0].previously_selected_ = true; // The first output was selected internally
        }
      }
      processing_benchmarker.stop();
      guidance_benchmarker.stop();
      PRM_LOG("=========== Done ============");

      return true; /* Succesful running */
    }
    catch (IntegrationException &ie)
    {
      LOG_WARN("Integration exception called");
      splines_.clear();
      paths_.clear();
      BENCHMARKERS.getBenchmarker("Guidance Planner").stop();
      return false;
    }
  }

  /// 逐条用本帧环境比较当前输出和前一帧几何路径。等价时继承首个匹配项的类别 ID 和选中标记，颜色冲突时取新色。
  /// 历史 ID 在分配新类别前占用。命中计数达到历史长度后停止匹配，单个历史项并未从候选集中移除。
  void GlobalGuidance::IdentifyPreviousHomologies(std::vector<GlobalGuidance::OutputTrajectory> &outputs)
  {
    // 用本帧环境比较当前和历史几何路径，继承首个匹配项的类别 ID 与选中标记。
    // 命中时给计数器加一，但不会将历史项从后续候选中移除，因此可出现重复继承同一类别 ID。

    // Set up the new IDs
    IDAssigner id_assigner_(config_->n_paths_);
    for (auto &previous_output : previous_outputs_)
      id_assigner_.MarkIDAsUsed(previous_output.topology_class); // Mark all previous IDs as used

    // Find previously existing topology classes in the new outputs
    int previous_outputs_identified = 0;
    for (auto &output : outputs)
    {
      output.is_new_topology_ = true;

      if (previous_outputs_identified < (int)previous_outputs_.size()) // If not all previous outputs are identified yet
      {
        for (size_t i = 0; i < previous_outputs_.size(); i++) // Go through the previous outputs
        {
          auto &previous_output = previous_outputs_[i];
          if (prm_.AreHomotopicEquivalent(output.path, previous_output.path))
          {
            if (previous_output.previously_selected_)
              output.previously_selected_ = true; // Mark the selected output
            else
              output.previously_selected_ = false;

            output.is_new_topology_ = false;

            output.topology_class = previous_output.topology_class; // Copy the topology class

            bool color_available = color_manager_->ClaimColor(previous_output.color_);
            if (color_available) // It can happen that a previous homotopy (w.r.t old obstacles) results in more than one new homotopy
              output.color_ = previous_output.color_;
            else
              output.color_ = color_manager_->GetColor();

            PRM_LOG("Found existing topology class (ID = " << output.topology_class << ", S = " << output.previously_selected_ << ")");
            previous_outputs_identified++;
            break;
          }
        }
      }

      if (output.is_new_topology_)
      {
        output.topology_class = id_assigner_.GetID();
        PRM_LOG("Found a new topology class (ID = " << output.topology_class << ")");
      }
    }

    for (auto &output : outputs)
    {
      if (output.is_new_topology_)
        output.color_ = color_manager_->GetColor();
    }
  }

  /// 通过末节点 ID 找目标代价，返回 1000*goal.cost - Length3D()，供完整候选按升序排序。
  /// 同一目标代价下，长度更大的路径得分更低。局部连接器替换使用单独的 FirstPathIsBetter 规则。
  double GlobalGuidance::PathSelectionCost(const GeometricPath &path)
  {
    // 全路径排序按该标量升序。保留上游的负长度项，因此目标成本相同时，较大的 Length3D 排在前面。
    return 1000. * Goal::FindGoalWithNode(*prm_.GetGoals(), path.GetEnd()).cost - path.Length3D();
    // return 1000 * path.nodes_.back()->point_.Pos()(0) - path.Length3D();
  }

  /// 为现有输出计算目标代价、样条速度和加速度的加权和，历史选中项再乘一致性权重的倒数。
  /// 按分数对索引排序并重排传入的数组，同时保存 sorted_indices_。Update 中的调用当前处于注释状态。
  void GlobalGuidance::OrderOutputByHeuristic(std::vector<OutputTrajectory> &outputs)
  {
    // 保留的样条排序实现。当前 Update 未调用此函数，配置中的 selection_weights 不改变默认顺序。
    if (outputs.size() == 0)
      return;

    PRM_LOG("OrderOutputByHeuristic");

    // Select the most suitable guidance trajectory
    std::vector<double> heuristics;
    for (auto &output : outputs)
    {
      // Add costs for all splines
      double heuristic = 0.;

      double goal_cost = Goal::FindGoalWithNode(*prm_.GetGoals(), output.path.path.GetEnd()).cost;
      heuristic += goal_cost * config_->selection_weight_length_;

      heuristic += output.spline.WeightVelocity() * config_->selection_weight_velocity_;
      heuristic += output.spline.WeightAcceleration() * config_->selection_weight_acceleration_;

      if (output.previously_selected_)
        heuristic *= 1. / config_->selection_weight_consistency_; // Prefer the previously selected output
      heuristics.push_back(heuristic);
    }

    // Sort splines by the heuristic
    std::vector<int> indices(splines_.size());
    std::iota(indices.begin(), indices.end(), 0);
    // 排序只移动索引，比较时仍从原始结果的下标读取已算好的代价。
    std::sort(indices.begin(), indices.end(), [&](const int a, const int b)
              { return heuristics[a] < heuristics[b]; });
    sorted_indices_ = indices;

    // Apply the sorting to the splines vector
    std::vector<OutputTrajectory> ordered_outputs;
    for (size_t i = 0; i < outputs.size(); i++)
      ordered_outputs.emplace_back(outputs[indices[i]]);
    outputs = ordered_outputs;
  }

  /// 保留学习式输出排序入口。当前函数仅接收并忽略 outputs，历史轨迹打包和服务评分流程保留在注释中。
  void GlobalGuidance::OrderOutputByLearning(std::vector<OutputTrajectory> &outputs)
  {
    (void)outputs;
    // if (outputs.size() <= 1)
    //   return;

    // PRM_LOG("OrderOutputByLearning");

    // guidance_planner::select_guidance srv;
    // for (size_t i = 0; i < outputs.size(); i++)
    // {
    //   guidance_planner::RightAvoidanceMSG h_signature_msg;
    //   GuidancePlanner::Goal main_goal = *std::min_element(goals_.begin(), goals_.end(),
    //                                                       [&](const GuidancePlanner::Goal &a, const GuidancePlanner::Goal &b)
    //                                                       { return a.cost < b.cost; });
    //   if (goals_.front().cost <= main_goal.cost)
    //     main_goal = goals_.front();

    //   std::vector<bool> right = PassesRight(i, main_goal.pos);
    //   for (size_t i_obs = 0; i_obs < right.size(); i_obs++)
    //     h_signature_msg.right_avoidance.push_back((double)right[i_obs]);

    //   srv.request.h_signatures.push_back(h_signature_msg);
    // }

    // // The trained timestep is 0.4
    // auto &poses_list = learning_guidance_.GetPosesList();
    // double full_diff = (poses_list.back().timestamp - poses_list.front().timestamp).toSec();
    // double time_diff = full_diff - (std::fmod(full_diff, 0.4));
    // for (size_t i_poses = 0; i_poses < poses_list.size(); i_poses++)
    // {
    //   if ((poses_list.back().timestamp - poses_list[i_poses].timestamp).toSec() <= time_diff)
    //   {
    //     srv.request.robot_trajectory.x.push_back(poses_list[i_poses].position.x());
    //     srv.request.robot_trajectory.y.push_back(poses_list[i_poses].position.y());
    //     // ROS_INFO_STREAM("time diff: " << time_diff << " -> " << (poses_list.back().timestamp - poses_list[i_poses].timestamp).toSec());
    //     time_diff -= 0.4;
    //   }
    // }

    // for (auto &obs_saved : learning_guidance_.GetPreviousObstacles())
    // {
    //   guidance_planner::ObstacleMSG obs_aux;
    //   obs_aux.id = obs_saved.id_;
    //   obs_aux.radius = obs_saved.radius_;
    //   full_diff = (obs_saved.positions_.back().timestamp - obs_saved.positions_.front().timestamp).toSec();
    //   time_diff = full_diff - (std::fmod(full_diff, 0.4));

    //   for (size_t i_poses = 0; i_poses < obs_saved.positions_.size(); i_poses++)
    //   {

    //     if ((obs_saved.positions_.back().timestamp - obs_saved.positions_[i_poses].timestamp).toSec() <= time_diff)
    //     {
    //       obs_aux.pos_x.push_back(obs_saved.positions_[i_poses].position.x());
    //       obs_aux.pos_y.push_back(obs_saved.positions_[i_poses].position.y());
    //       time_diff -= 0.4;
    //     }
    //   }

    //   srv.request.previous_obstacles.push_back(obs_aux);
    // }

    // if (learning_guidance_.CallServer(srv))
    // {
    //   // Sort splines by the heuristic
    //   std::vector<int> indices(splines_.size());
    //   // ROS_INFO_STREAM(previous_outputs_[0].path);

    //   for (size_t i_output = 0; i_output < outputs.size(); i_output++)
    //   {
    //     if (outputs[i_output].previously_selected_)
    //       srv.response.cost_guidances[i_output] *= 1. / config_->selection_weight_consistency_;
    //   }

    //   std::iota(indices.begin(), indices.end(), 0);
    //   std::sort(indices.begin(), indices.end(), [&](const int a, const int b)
    //             { return srv.response.cost_guidances[a] < srv.response.cost_guidances[b]; });
    //   sorted_indices_ = indices;

    //   // Apply the sorting to the splines vector
    //   std::vector<OutputTrajectory> ordered_outputs;
    //   for (size_t i = 0; i < outputs.size(); i++)
    //     ordered_outputs.push_back(outputs[indices[i]]);
    //   outputs = ordered_outputs;
    // }
    // else
    // {
    //   ROS_ERROR_ONCE("Failed to call service select_guidance");
    //   OrderOutputByHeuristic(outputs);
    // }
  }

  /// 在已排序的候选上执行贪心拓扑去重。先保留首项，后续每条路径只与已保留的代表比较。
  /// 命中任一等价代表即跳过。保留数达到 n_paths_ 或候选用尽时，以代表序列原地替换 paths。
  void GlobalGuidance::KeepTopologyDistinctPaths(std::vector<GeometricPath> &paths)
  {
    PROFILE_FUNCTION();

    if (paths.size() == 0)
      return;

    // 前置条件：paths 已按 PathSelectionCost 升序排列。保留第一条后，依次拿候选与所有已保留代表比较。
    // 一次命中就淘汰候选；未命中任何代表才加入。达到 n_paths_ 即停止扫描，不再回到图中补搜。

    std::vector<GeometricPath> topology_distinct_paths; // Construct a new list with topology distinct paths
    topology_distinct_paths.emplace_back(paths.front());

    for (size_t i = 1; (i < paths.size()) && ((int)topology_distinct_paths.size() < config_->n_paths_); i++) // Up until n_paths_ are ready
    {
      auto &candidate_path = paths[i];

      bool distinct = true;
      for (auto &path : topology_distinct_paths) // If any of the paths in the list is equivalent with this one, it is not distinct
      {
        if (prm_.AreHomotopicEquivalent(path, candidate_path))
        {
          distinct = false;
          break;
        }
      }

      if (distinct)
        topology_distinct_paths.emplace_back(paths[i]); // Add a path if it is distinct from the topologies that we know
    }

    paths = topology_distinct_paths;
  }

  /// 丢弃当前几何路径、样条和历史输出，并重置 PRM 的种子和旧节点。
  /// 已存动态障碍继续占槽位，但预测被填成 (100,100)，长度为 N+1，半径置零。
  void GlobalGuidance::Reset()
  {
    PRM_LOG("Reset()");

    // Forget outputs
    paths_.clear();
    splines_.clear();
    outputs_.clear();
    previous_outputs_.clear();

    // Forget the graph
    prm_.Reset();

    for (auto &obstacle : obstacles_) // Ensure that the obstacles have long enough predictions
    {
      obstacle.positions_.resize(Config::N + 1);
      for (int k = 0; k <= Config::N; k++)
        obstacle.positions_[k] = Eigen::Vector2d(100., 100.);

      obstacle.radius_ = 0.;
    }
  }

  /// 按当前输出下标返回内部对象引用，默认下标 0 对应排序后首项。调用方需提供非负下标。
  /// 超过当前输出数时告警并返回 Empty 的备用对象，之后调用 Update 会重建当前输出数组。
  GlobalGuidance::OutputTrajectory &GlobalGuidance::GetGuidanceTrajectory(int trajectory_id)
  {
    if (trajectory_id >= (int)outputs_.size())
    {
      LOG_WARN("Trying to retrieve a trajectory that does not exist!");

      if (no_message_sent_yet_ && outputs_.size() == 0)
      {
        // ROS_WARN("The guidance planner could not find a path");
        no_message_sent_yet_ = false;
      }

      return GlobalGuidance::OutputTrajectory::Empty(start_, config_.get());
    }

    return outputs_[trajectory_id]; // Return the guidance trajectory
  }

  /// 保留按输出下标查询绕行方向的接口。当前实现对任意输出和目标返回空向量，路径补终点和 PRM 转发仍在注释中。
  std::vector<bool> GlobalGuidance::PassesRight(int output_id, const Eigen::Vector2d &goal)
  {
    return {};
    // if (output_id >= (int)outputs_.size())
    // {
    //   LOG_WARN("Trying to get the cost of a trajectory that does not exist!");
    //   std::vector<bool> empty;
    //   return empty;
    // }
    // GuidancePlanner::GeometricPath h_def_path = outputs_[output_id].path;
    // GuidancePlanner::SpaceTimePoint goal_point(goal.x(), goal.y(), h_def_path.GetEnd()->point_.Time());
    // GuidancePlanner::Node goal_node(h_def_path.GetEnd()->id_, goal_point, h_def_path.GetEnd()->type_);
    // h_def_path.nodes_.push_back(&goal_node);
    // return prm_.PassesRight(h_def_path); // Return the guidance trajectory
  }

  /// 选择指定输出的几何路径，并和传入路径计算 Homology 连续差异。
  /// 输出下标达到数组上界时返回 -1。调用方应传非负下标并使用 Homology 比较器。
  double GlobalGuidance::GetHomotopicCost(int output_id, const GeometricPath &path)
  {
    if (output_id >= (int)outputs_.size())
    {
      LOG_WARN("Trying to get the cost of a path that does not exist!");
      return -1;
    }

    return this->prm_.GetHomotopicCost(outputs_[output_id].path, path); // Return the guidance trajectory
  }

  /// 先取消此前下标在历史数组中的选中标记，再按 topology_class 查找当前输出。
  /// set_none 为真时仅清除选择。否则要求类别存在，并要求历史数组有其对应槽位，最后更新选中下标和历史标记。
  void GlobalGuidance::OverrideSelectedTrajectory(int topology_class, bool set_none)
  {
    // 入参是拓扑类别 ID。在线性查找后用输出下标更新历史选中标记，输出顺序保持原样。
    if (selected_id_ != -1)
      previous_outputs_[selected_id_].previously_selected_ = false; // Undo the last selection

    if (!set_none)
    {
      int output_id = -1; // Find the topology class
      for (size_t i = 0; i < outputs_.size(); i++)
      {
        if (outputs_[i].topology_class == topology_class)
        {
          output_id = i;
          break;
        }
      }

      ROSTOOLS_ASSERT(output_id != -1, "Trying to select a topology class that does not exist");

      previous_outputs_[output_id].previously_selected_ = true; // But the given one was
      selected_id_ = output_id;
    }
    else
    {
      selected_id_ = -1;
    }
  }

  /// 将本轮实际生成的输出数量转换为 int 返回，用于遍历或判断是否有解。它由 DFS 成果和拓扑筛选结果决定。
  int GlobalGuidance::NumberOfGuidanceTrajectories() const { return (int)(outputs_.size()); }

  /// 按当前几何路径顺序查找第一条与 path 拓扑等价的路径，返回其数组索引，全部不匹配时返回 -1。
  /// 比较使用本轮 PRM 的环境和比较器。
  int GlobalGuidance::GetIdSamePath(const GeometricPath &path) // Not used!
  {
    for (size_t return_id = 0; return_id < this->paths_.size(); return_id++)
    {
      if (prm_.AreHomotopicEquivalent(path, paths_[return_id]))
      {
        return return_id;
      }
    }
    return -1;
  }

  /// 发布动态障碍、PRM 图和输出轨迹。highlight_selected 和 only_path_nr 控制轨迹高亮及单条过滤。
  /// 启用 debug_visuals_ 时另外发布几何路径、样条控制点和距离参数化曲线。
  void GlobalGuidance::Visualize(bool highlight_selected, int only_path_nr)
  {
    PROFILE_SCOPE("GlobalGuidance::Visualize");
    PRM_LOG("======== Visualization ==========");
    VisualizeObstacles();
    prm_.Visualize();
    VisualizeTrajectories(highlight_selected, only_path_nr);

    if (config_->debug_visuals_)
    {
      VisualizeGeometricPaths(only_path_nr);
      VisualizeSplinePoints();
      VisualizeDebug();
    }
    PRM_LOG("=================================");
  }

  /** @brief Helper function*/
  /// 把几何路径各条边的端点投影到 (x,y,t) 后加入传入的线标记。
  /// 此函数仅追加线段，调用方负责分配颜色、厚度和发布时机。
  void GlobalGuidance::VisualizePath(RosTools::ROSLine &line, GeometricPath &path)
  {
    for (auto &connection : path.GetConnections())
      line.addLine(connection->getStart()->point_.MapToTime(), connection->getEnd()->point_.MapToTime());
  }

  /// 为输出中的几何路径按类别颜色绘制时空折线。path_nr 为 -1 时绘制全部，其他值只显示匹配的下标。
  /// 渲染使用 GeometricPath 的边端点，便于与样条输出图层对照。
  void GlobalGuidance::VisualizeGeometricPaths(int path_nr)
  {
    auto &path_visuals = VISUALS.getPublisher("guidance_planner/geometric_paths");

    RosTools::ROSLine &path_line = path_visuals.getNewLine();
    path_line.setScale(0.15, 0.15, 0.15);

    // Visualize the path for each output
    for (size_t i = 0; i < outputs_.size(); i++)
    {
      auto &path = outputs_[i].path;

      if (path_nr != -1 && path_nr != (int)i)
        continue;

      /*if (previous_outputs_[i].previously_selected_)
        path_line.setColorInt(4, 1., RosTools::Colormap::BRUNO);
      else*/
      path_line.setColorInt(outputs_[i].color_, config_->n_paths_, 0.75);

      VisualizePath(path_line, path.path);
    }

    path_visuals.publish();
  }

  /// 遍历本轮已拟合的样条，委托每条样条绘制其原始和优化控制点及起点速度。各样条自行发布标记。
  void GlobalGuidance::VisualizeSplinePoints()
  {
    // CONTROL POINTS OF CUBIC SPLINES
    for (auto &spline : splines_)
      spline.Visualize();
  }

  /// 将每个动态障碍在 k=0..N-1 的预测中心绘成时空圆柱，圆柱直径为两倍半径、高度为 DT。
  /// 第三坐标用秒，透明度随预测步与配置变化。绘制完成后批量发布。
  void GlobalGuidance::VisualizeObstacles()
  {
    auto &obstacle_visuals = VISUALS.getPublisher("guidance_planner/obstacles_3d");
    auto &disc = obstacle_visuals.getNewPointMarker("CYLINDER");

    // Visualize the obstacles
    int j = 0;
    for (auto &obstacle : obstacles_)
    {
      disc.setScale(obstacle.radius_ * 2., obstacle.radius_ * 2., Config::DT);
      for (int k = 0; k < Config::N; k++)
      {
        // Transparent
        // disc.setColorInt(obstacle.id_, (1. - config_->visuals_transparency_) * std::pow(((double)(Config::N - k + 2)) / (double)Config::N + 2, 2.), RosTools::Colormap::BRUNO);
        // disc.setColorInt(2, (1. - config_->visuals_transparency_) * std::pow(((double)(Config::N - k + 2)) / (double)Config::N + 2, 2.), RosTools::Colormap::BRUNO);
        disc.setColor(25. / 256., 138. / 256., 89. / 256., (1. - config_->visuals_transparency_) * std::pow(((double)(Config::N - k + 2)) / (double)Config::N + 2, 2.));
        disc.addPointMarker(Eigen::Vector3d(obstacle.positions_[k](0), obstacle.positions_[k](1), (float)k * Config::DT));
      }

      j++;
    }
    obstacle_visuals.publish();
  }

  /// 从样条取 (x,y,t) 点并连线，按选中历史或类别颜色绘制。可按数组下标只画一条，并按配置标注拓扑类别 ID。
  /// 高亮分支读取对应的历史槽位，调用时需保证所显示下标在历史数组中可用。
  void GlobalGuidance::VisualizeTrajectories(bool highlight_selected, int path_nr)
  {
    auto &trajectory_visuals = VISUALS.getPublisher("guidance_planner/trajectories");
    bool add_dots = false;

    RosTools::ROSLine &line = trajectory_visuals.getNewLine();
    line.setScale(0.15, 0.15);

    RosTools::ROSPointMarker &dots = trajectory_visuals.getNewPointMarker("SPHERE");
    if (add_dots)
    {
      dots.setColor(0., 0., 0., 1.);
      dots.setScale(0.15, 0.15, 0.15);
    }

    RosTools::ROSTextMarker text_marker = trajectory_visuals.getNewTextMarker();
    text_marker.setScale(1.0);

    for (size_t i = 0; i < outputs_.size(); i++)
    {
      auto &spline = outputs_[i].spline;

      if (path_nr != -1 && path_nr != (int)i)
        continue;

      if (highlight_selected && previous_outputs_[i].previously_selected_)
      {
        // line.setScale(0.3, 0.3);

        if (config_->use_learning) // Blue
        {
          text_marker.setColorInt(3.0, 1.0, RosTools::Colormap::BRUNO);
          line.setColorInt(3.0, 1.0, RosTools::Colormap::BRUNO);
        }
        else // Red
        {
          text_marker.setColor(131. / 255., 10. / 255., 72. / 255., 1.0);
          line.setColor(131. / 255., 10. / 255., 72. / 255., 1.0);
        }
      }
      else // Color scale
      {
        line.setScale(0.15, 0.15);
        line.setColorInt(outputs_[i].color_, config_->n_paths_, 1.0); // 0.75);
      }

      std::vector<Eigen::Vector3d> &points = spline.GetSamples(); // Get samples on the current spline

      if (config_->show_trajectory_indices_)
      {
        text_marker.setText(std::to_string(outputs_[i].topology_class)); // Add the spline number
        text_marker.setColorInt(outputs_[i].color_, config_->n_paths_, 1.);
      }

      // Draw a line for the time scaled points
      for (size_t j = 0; j < points.size(); j++)
      {
        Eigen::Vector3d &cur_vec = points[j];

        if (add_dots)
          dots.addPointMarker(cur_vec);

        if (j > 0)
        {
          Eigen::Vector3d &prev_vec = points[j - 1];
          line.addLine(prev_vec, cur_vec);
        }
      }

      if (config_->show_trajectory_indices_)
        text_marker.addPointMarker(points.back() + Eigen::Vector3d(0., 0., 3.0));
    }
    trajectory_visuals.publish();
  }

  /// 若有样条，取第一条的距离参数化平面路径，逐段以 0.1 的参数步长加线，最多遍历前 20 段。
  /// 颜色按段区分，输出用于观察选中参考线形状。
  void GlobalGuidance::VisualizeDebug()
  {
    if (splines_.size() != 0)
    {
      auto &spline_visuals = VISUALS.getPublisher("guidance_planner/spline");
      // VISUALIZE THE USED PART OF THE SPLINE //
      RosTools::ROSLine &guidance_path = spline_visuals.getNewLine();

      if (splines_.size() > 0)
      {
        guidance_path.setScale(0.15, 0.15);

        int n_segments = 20;
        double step = 0.1;
        int offset = 0; // The first segment is indexed as such

        RosTools::Spline2D &selected_spline = splines_[0].GetPath();

        // Go through all used segments and plot them
        for (int i = offset; i < std::min(offset + n_segments, selected_spline.numSegments()); i++)
        {
          double start_segment = selected_spline.getSegmentStart(i);
          double end_segment = selected_spline.getSegmentStart(i + 1);

          guidance_path.setColorInt(i, 10, 0.7);

          for (double t = start_segment + step; t <= end_segment; t += step)
          {
            guidance_path.addLine(selected_spline.getPoint(t), selected_spline.getPoint(t - step), 0.1);
          }
        }
      }
      spline_visuals.publish();
    }
  }

  /// 将最近的建图耗时和后处理耗时追加到 DataSaver，再由 PRM 导出拓扑比较累计耗时。
  void GlobalGuidance::saveData(RosTools::DataSaver &data_saver) // Export data for analysis
  {
    data_saver.AddData("prm_runtime", BENCHMARKERS.getBenchmarker("PRM").getLast());
    data_saver.AddData("processing_runtime", BENCHMARKERS.getBenchmarker("processing").getLast());
    prm_.saveData(data_saver);
  }

  /// 返回 Guidance Planner 计时器最近一次已记录的整轮耗时。
  double GlobalGuidance::GetLastRuntime()
  {
    return BENCHMARKERS.getBenchmarker("Guidance Planner").getLast();
  }

} // namespace GuidancePlanner

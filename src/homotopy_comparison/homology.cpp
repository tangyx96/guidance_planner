#include "guidance_planner/homotopy_comparison/homology.h"

#include <ros_tools/visuals.h>

#include <guidance_planner/environment.h>

namespace GuidancePlanner
{
  /// 保存是否用常速度简化障碍骨架的开关。分配 8 套 GSL 工作区、参数和回调，按线程编号为逐段积分选用。
  /// 每套回调通过 GSLParams 指向当前比较器，由积分时填入机器人路径段端点。
  Homology::Homology(bool assume_constant_velocity)
      : assume_constant_velocity_(assume_constant_velocity)
  {
    // Initialize workspace, parameters, functions
    // For multithreading!
    gsl_ws_.resize(8);
    gsl_params_.resize(8);
    gsl_f_.resize(8);
    for (int i = 0; i < 8; i++)
    {
      gsl_ws_[i] = gsl_integration_workspace_alloc(GSL_POINTS);
      gsl_params_[i].homology_class = this;

      gsl_f_[i].function = &Homology::GSLHValue;
      gsl_f_[i].params = &gsl_params_[i];
    }

    fraction_ = 1. / ((double)Config::N);
  }

  /// 逐个释放构造时分配的 GSL 工作区。缓存和障碍骨架随成员容器自动释放。
  Homology::~Homology()
  {

    for (int i = 0; i < 8; i++)
    {
      gsl_integration_workspace_free(gsl_ws_[i]);
    }
  }

  /** @brief: https://link.springer.com/article/10.1007/s10514-012-9304-1 */
  /// 为两个几何路径取逐障碍积分缓存，依次计算 H(a)+H(a终点→b终点)-H(b)。
  /// 任一动态障碍的差值绝对值达到 0.1 即判不同。compute_all 为真时仍继续填充后续障碍缓存。
  /// 相同起点时上述三段闭合。跨帧起点不同时，当前实现仍沿用同一公式。
  bool Homology::AreEquivalent(const GeometricPath &a, const GeometricPath &b, Environment &environment, bool compute_all)
  {
    // 按动态障碍逐维比较 H 值。累加方向为沿 a 前进、从 a 终点直连 b 终点、沿 b 反向返回。
    // 建图和同帧筛选的路径共享起点。公式只显式补终点连线，跨帧时仍使用同一公式和本帧障碍。
    // 任一障碍满足 |h| >= 0.1 即判不同；compute_all=true 时继续填充后续障碍缓存。
    bool equivalent = true;
    // Retrieve cached h values over the obstacles (i.e., a vector)
    std::vector<double> &cached_a = cached_values_[a]; // Note: will create the cache if it does not exist
    std::vector<double> &cached_b = cached_values_[b]; // Note: will create the cache if it does not exist

    auto &obstacles = environment.GetDynamicObstacles();
    double h;

    ComputeObstacleLoops(obstacles);

    // For each obstacle
    for (size_t obstacle_id = 0; obstacle_id < obstacles.size(); obstacle_id++)
    {
      LoadObstacle(obstacle_id);

      // Initialize the integration
      h = 0;
      h += PathHValue(a, cached_a, obstacle_id); // Integrate over path A

      // Connect end points of a and b
      {
        gsl_params_[0].start = a.GetEnd()->point_.PosTime();
        gsl_params_[0].end = b.GetEnd()->point_.PosTime();

        // double result = 0.;
        // NumericalIntegration(result, &gsl_params_[0]);

        double result, error;
        gsl_integration_qag(&gsl_f_[0], 0, 1, GSL_ACCURACY, 0, GSL_POINTS, GSL_INTEG_GAUSS15, gsl_ws_[0], &result, &error);

        h += result;
      }

      h -= PathHValue(b, cached_b, obstacle_id); // Integrate over path B

      // If it is not zero, then these paths are homology distinct!
      if (std::abs(h) >= 1e-1)
      {
        if (!compute_all)
          return false;
        else
          equivalent = false;
      }
      // If is zero, keep checking the other obstacles
    }

    return equivalent; // If none of them are distinct, then the two paths are homology equivalent!
  }

  /** @brief: https://link.springer.com/article/10.1007/s10514-012-9304-1 */
  /// 对每个动态障碍计算和 AreEquivalent 相同的 H 差值，累计绝对值并返回平方根。
  /// 使用相同的单路径缓存和终点补边方法。返回连续差异标量，用于外部查询。
  double Homology::GetCost(const GeometricPath &a, const GeometricPath &b, Environment &environment)
  {
    // 采用与 AreEquivalent 相同的每障碍差值，返回 sqrt(sum(|h|))，用于查询连续差异。
    // Retrieve cached h values over the obstacles (i.e., a vector)
    std::vector<double> &cached_a = cached_values_[a]; // Note: will create the cache if it does not exist
    std::vector<double> &cached_b = cached_values_[b]; // Note: will create the cache if it does not exist

    auto &obstacles = environment.GetDynamicObstacles();
    double h, h_total = 0;

    ComputeObstacleLoops(obstacles);

    // For each obstacle
    for (size_t obstacle_id = 0; obstacle_id < obstacles.size(); obstacle_id++)
    {
      LoadObstacle(obstacle_id);

      // Initialize the integration
      h = 0;
      h += PathHValue(a, cached_a, obstacle_id); // Integrate over path A

      // Connect end points of a and b
      {
        gsl_params_[0].start = a.GetEnd()->point_.PosTime();
        gsl_params_[0].end = b.GetEnd()->point_.PosTime();

        double result, error;

        gsl_integration_qag(&gsl_f_[0], 0, 1, GSL_ACCURACY, 0, GSL_POINTS, GSL_INTEG_GAUSS15, gsl_ws_[0], &result, &error);

        h += result;
      }

      h -= PathHValue(b, cached_b, obstacle_id); // Integrate over path B
      h_total += abs(h);
      // If is zero, keep checking the other obstacles
    }

    return sqrt(h_total); // If none of them are distinct, then the two paths are homology equivalent!
  }

  /// 保留逐障碍绕行方向接口。当前返回动态障碍数量个 false，占位结果与 path 的几何无关。
  /// 与假想恒向左路径比较的实现当前处于注释中。
  std::vector<bool> Homology::LeftPassingVector(const GeometricPath &path, Environment &environment)
  {
    // Disabled!
    auto &obstacles = environment.GetDynamicObstacles();
    // std::vector<double> results_h(obstacles.size());
    std::vector<bool> results(obstacles.size(), false);
    return results;

    // std::list<Node> always_left_nodes;
    // std::vector<Node *> always_left_node_ptrs;

    // double max_time = path.GetEnd()->point_.Time();

    // // In principle we could pass the pointer, but this is clearer
    // always_left_nodes.emplace_back(*(path.GetStart())); // Start in the same point
    // // Go down
    // always_left_nodes.emplace_back(1, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1), -0.5), NodeType::NONE);

    // // Go back
    // // always_left_nodes.emplace_back(2, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0) - 100, path.nodes_[0]->point_.Pos()(1), -0.5), NodeType::NONE);
    // // Go left = move towards the negative y
    // // always_left_nodes.emplace_back(3, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0) - 100, path.nodes_[0]->point_.Pos()(1) - 100, -0.5), NodeType::NONE);
    // // // Go up
    // // always_left_nodes.emplace_back(4, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0) - 100, path.nodes_[0]->point_.Pos()(1) - 100, max_time + 0.5), NodeType::NONE);
    // // // Go front
    // // always_left_nodes.emplace_back(5, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0) + 100, path.nodes_[0]->point_.Pos()(1) - 100, max_time + 0.5), NodeType::NONE);
    // // // Go to the goal position in y, remaining above and in front of it
    // // always_left_nodes.emplace_back(6, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0) + 100, path.nodes_.back()->point_.Pos()(1), max_time + 0.5), NodeType::NONE);
    // // // Go to the goal position in (x, y), remaining just above it
    // // always_left_nodes.emplace_back(7, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0), path.nodes_.back()->point_.Pos()(1), max_time + 0.5), NodeType::NONE);
    // // Go left = move towards the negative y
    // always_left_nodes.emplace_back(2, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1) - 100, -0.5), NodeType::NONE);
    // // Go up
    // always_left_nodes.emplace_back(3, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1) - 100, max_time + 0.5), NodeType::NONE);
    // // Go to the goal position in (x)
    // always_left_nodes.emplace_back(4, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1) - 100, max_time + 0.5), NodeType::NONE);
    // // Go to the goal position in (x, y), remaining just above it
    // always_left_nodes.emplace_back(5, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0), path.nodes_.back()->point_.Pos()(1), max_time + 0.5), NodeType::NONE);
    // // always_left_nodes.emplace_back(2, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1) - 100, -0.5), NodeType::NONE);
    // // always_left_nodes.emplace_back(3, SpaceTimePoint(path.nodes_[0]->point_.Pos()(0), path.nodes_[0]->point_.Pos()(1) - 100, max_time + 0.5), NodeType::NONE);
    // // always_left_nodes.emplace_back(4, SpaceTimePoint(path.nodes_.back()->point_.Pos()(0), path.nodes_.back()->point_.Pos()(1), max_time + 0.5), NodeType::NONE);
    // // Connect to the given path
    // always_left_nodes.emplace_back(*(path.nodes_.back()));

    // for (auto &node : always_left_nodes)
    //   always_left_node_ptrs.push_back(&node);

    // GeometricPath always_left_path(always_left_node_ptrs);

    // AreEquivalent(always_left_path, path, environment, true);

    // // Retrieve the values from the cache
    // std::vector<double> &cached_a = cached_values_[always_left_path]; // Note: will create the cache if it does not exist
    // std::vector<double> &cached_b = cached_values_[path];             // Note: will create the cache if it does not exist

    // for (size_t i = 0; i < cached_a.size(); i++)
    // {
    //   results_h[i] = cached_a[i] - cached_b[i];
    //   results[i] = std::abs(results_h[i]) < 0.1; // If we are in the same homology as "always left", then we are going left here
    // }

    // return results;
  }

  /// 从 GSL 回调参数取路径段端点，用 lambda 线性插值得到积分位置 r，并取端点差作为 dr。
  /// 返回当前已载入障碍骨架在 r 沿 dr 的场贡献，供积分器在 [0,1] 上求积。
  double Homology::GSLHValue(double lambda, void *params)
  {
    // 对机器人路径的一段按 lambda 从 0 积到 1，位置为线性插值，切向 dr 为端点差。
    GSLParams *p = (GSLParams *)params; // Cast to correct parameters

    // Given this lambda
    Eigen::Vector3d r = Homology::Line(p->start, p->end, lambda);
    Eigen::Vector3d dr = p->end - p->start;

    return p->homology_class->ObstacleHValue(r, dr);
  }

  /// 遍历当前障碍骨架的连续有向段，将各段在路径位置 r 沿切向 dr 的贡献求和。
  /// 最后一段从骨架末点返回首点，再把总贡献乘以 1/(4π) 返回。
  double Homology::ObstacleHValue(const Eigen::Vector3d &r, const Eigen::Vector3d &dr)
  {
    // 叠加当前障碍闭合骨架各有向线段对该路径点的贡献，再乘 1/(4π)。
    double h = 0;

    // H-signature over the segments in the obstacle skeleton from start to end
    for (size_t obstacle_segment = 1; obstacle_segment < obstacle_segments_.size(); obstacle_segment++)
      h += SegmentHValue(obstacle_segments_[obstacle_segment - 1], obstacle_segments_[obstacle_segment], r, dr);

    h += SegmentHValue(obstacle_segments_.back(), obstacle_segments_[0], r, dr); // Connect the end and the start

    // h += SegmentHValue(obstacle_p1_, obstacle_p2_, r, dr); // The obstacle itself
    // h += SegmentHValue(obstacle_p2_, obstacle_p3_, r, dr); // A line above the state-space
    // h += SegmentHValue(obstacle_p3_, obstacle_p4_, r, dr); // A downwards line
    // h += SegmentHValue(obstacle_p4_, obstacle_p1_, r, dr); // Close the loop
    return h * (1. / (4. * M_PI));
  }

  // Start and end relate to obstacle start and end positions of an obstacle segment
  /// 从路径积分点 r 指向障碍段两端构造 p_i、p_j，通过两次叉积得到辅助向量 d。
  /// 取由 d、两端向量及其范数组合的向量场与 dr 点积。退化段和骨架上的点会使分母趋近零。
  double Homology::SegmentHValue(const Eigen::Vector3d &start, const Eigen::Vector3d &end, const Eigen::Vector3d &r, const Eigen::Vector3d &dr)
  {
    // p_i 和 p_j 是从积分点指向障碍骨架端点的向量；由叉积构造线段场，
    // 最后与路径切向量 dr 点乘，得到这一障碍段沿机器人路径的积分被积值。
    Eigen::Vector3d p_i = start - r;
    Eigen::Vector3d p_j = end - r;

    Eigen::Vector3d d = (end - start).cross(p_i.cross(p_j)) / std::pow((end - start).norm(), 2.);
    Eigen::Vector3d h = 1. / std::pow(d.norm(), 2.) * (d.cross(p_j) / p_j.norm() - d.cross(p_i) / p_i.norm());
    return h.transpose() * dr;
  }

  /// 按数组下标复制已构建的一条障碍骨架到积分共享的 obstacle_segments_。
  /// 调用前需已运行 ComputeObstacleLoops，且 i 对应该骨架列表的有效下标。
  void Homology::LoadObstacle(int i)
  {
    obstacle_segments_ = obstacle_points_[i];
  }

  /// 若本轮尚无骨架且障碍非空，则为每个动态中心轨迹生成一条分段闭合骨架。
  /// 用 k=-1 的首步下延点开始，按配置接完整预测或仅接末项。末端上提后沿负 x 平移，再回到 k=-1。
  /// 骨架坐标为 (x,y,k)，收尾连线由 ObstacleHValue 加入。结果在本轮首次生成后复用。
  void Homology::ComputeObstacleLoops(const std::vector<Obstacle> &obstacles)
  {
    // 障碍骨架只在本帧第一次需要时生成，使用 (x,y,k) 中心线。先从 k=-1 延伸到预测末端，
    // 再升高一格、沿负 x 移出 HSIGNATURE_RANGE、降到起始时间，最后由积分函数补上闭合边。
    // 常速度模式以起始下方点直连末项预测；另一模式把 positions_ 的各项都加入骨架。
    if (!obstacle_points_ready_ && obstacles.size() > 0)
    {
      obstacle_points_.resize(obstacles.size());
      for (size_t o = 0; o < obstacle_points_.size(); o++)
      {
        obstacle_points_[o].clear();
        obstacle_points_[o].reserve(obstacles[o].positions_.size() + 4); // Positions is from 0 to N, we need 0 / 1 - N / +
      }

      // Retrieve and set the obstacle skeleton
      for (size_t o = 0; o < obstacles.size(); o++)
      {
        const auto &obstacle = obstacles[o];

        Eigen::Vector3d start(obstacle.positions_[0](0), obstacle.positions_[0](1), 0);
        // Eigen::Vector3d end(obstacle.positions_.back()(0), obstacle.positions_.back()(1), Config::N);
        obstacle_points_[o].push_back(Eigen::Vector3d(start(0), start(1), -1)); // A start below the actual start

        if (!assume_constant_velocity_)
        {
          for (size_t p = 0; p < obstacle.positions_.size(); p++) // 包括 k=0 的当前障碍位置。
            obstacle_points_[o].push_back(Eigen::Vector3d(obstacle.positions_[p](0), obstacle.positions_[p](1), p));
        }
        else
        {
          // For constant velocity, one line is sufficient
          obstacle_points_[o].push_back(Eigen::Vector3d(obstacle.positions_.back()(0), obstacle.positions_.back()(1), obstacle.positions_.size() - 1));
        }
        // obstacle_points_[o].push_back(Line(start, end, -fraction_)); // A start below the actual start
        // obstacle_points_[0][i] = Line(start, end, -fraction_);                            // A start below the actual start
        // obstacle_points_[1][i] = Line(start, end, 1 + fraction_);                         // An end above the actual end
        // obstacle_points_[2][i] = obstacle_points_[1][i] + Eigen::Vector3d(-250., 0., 0.); // Move outside of the region

        obstacle_points_[o].push_back(obstacle_points_[o].back() + Eigen::Vector3d(0., 0., 1.));                // An end above the actual end
        obstacle_points_[o].push_back(obstacle_points_[o].back() + Eigen::Vector3d(-HSIGNATURE_RANGE, 0., 0.)); // Move outside of the region
        obstacle_points_[o].push_back(obstacle_points_[o].back());                                              // In that same (x,y) move down
        obstacle_points_[o].back()(2) = obstacle_points_[o][0](2);
        // obstacle_points_[3][i] = obstacle_points_[2][i];
        // obstacle_points_[3][i](2) = obstacle_points_[0][i](2); // Move down
      }
      obstacle_points_ready_ = true;
    }
  }

  /// 命中 path 与 obstacle_id 对应缓存时直接返回。否则取该路径的积分节点，逐相邻节点段应用 GSL 自适应积分。
  /// 结果顺序按障碍数组下标追加到 cached_h。外层须先载入该障碍，并按下标顺序填充缓存。
  double Homology::PathHValue(const GeometricPath &path, std::vector<double> &cached_h, const int obstacle_id)
  {
    // 缓存按路径和障碍数组下标索引，外层按障碍下标递增计算。逐段用 GSL 积分后求和，
    // 只缓存单条路径的积分；两条路径之间的终点连线由调用方单独积分。
    if (obstacle_id < (int)cached_h.size())
      return cached_h[obstacle_id]; // Retrieve from cache

    std::vector<SpaceTimePoint> integration_points = path.GetIntegrationNodes();

    std::vector<double> results(integration_points.size() - 1, 0);
    // #pragma omp parallel for num_threads(8)
    for (size_t n = 1; n < integration_points.size(); n++) // From the start to the end of a
    {
      double error;

      // #ifdef _OPENMP
      int thread_id = omp_get_thread_num();
      // #else
      // int thread_id = 0;
      // #endif
      gsl_params_[thread_id].start = integration_points[n - 1].PosTime();
      gsl_params_[thread_id].end = integration_points[n].PosTime();

      // NumericalIntegration(results[n - 1], &gsl_params_[thread_id]);

      gsl_integration_qag(&gsl_f_[thread_id], 0, 1, GSL_ACCURACY, 0, GSL_POINTS, GSL_INTEG_GAUSS15, gsl_ws_[thread_id], &results[n - 1], &error);
    }

    double h_value = 0;
    for (auto &partial_result : results)
      h_value += partial_result;

    cached_h.push_back(h_value); // Save in the cache
    return h_value;
  }

  /// 为 GSLHValue 保留固定 25 个区间的梯形积分实现。两端权重为 1/2，中间等距取样后整体乘以步长。
  /// result 由调用方提供。有效积分调用当前使用 GSL 的 qag，而此辅助函数未接入。
  inline void Homology::NumericalIntegration(double &result, void *params)
  {
    double num = 25.;
    result += Homology::GSLHValue(0., params) * 0.5;
    result += Homology::GSLHValue(1., params) * 0.5;

    for (double l = (1. / num); l < 1.; l += (1. / num))
      result += Homology::GSLHValue(l, params);

    result *= (1. / num);
  }

  /// 从当前缓存中逐一选取动态障碍骨架，按障碍 ID 着色，以秒为第三坐标绘制连续边及回到首点的闭合边。
  /// 骨架须已建立，绘制缩放作用在 LoadObstacle 得到的工作副本上。
  void Homology::Visualize(Environment &environment)
  {
    auto &debug_visuals = VISUALS.getPublisher("guidance_planner/homology");
    auto &line = debug_visuals.getNewLine();
    line.setScale(0.1);

    const auto &obstacles = environment.GetDynamicObstacles();
    for (size_t i = 0; i < obstacles.size(); i++)
    {
      const auto &obstacle = obstacles[i];
      line.setColorInt(obstacle.id_, 1., RosTools::Colormap::BRUNO);

      LoadObstacle(i);

      for (auto &p : obstacle_segments_)
        p(2) *= Config::DT; // Scale the time axis

      for (size_t p = 1; p < obstacle_segments_.size(); p++)
        line.addLine(obstacle_segments_[p - 1], obstacle_segments_[p]);
      // line.addBrokenLine(obstacle_segments_[p - 1], obstacle_segments_[p], 1.);

      line.addLine(obstacle_segments_.back(), obstacle_segments_.front());
      // line.addBrokenLine(obstacle_segments_.back(), obstacle_segments_.front(), 1.);

      // obstacle_p1_(2) *= Config::DT;
      // obstacle_p2_(2) *= Config::DT;
      // obstacle_p3_(2) *= Config::DT;
      // obstacle_p4_(2) *= Config::DT;

      // line.addBrokenLine(obstacle_p1_, obstacle_p2_, 1.);
      // line.addBrokenLine(obstacle_p2_, obstacle_p3_, 1.);
      // line.addBrokenLine(obstacle_p3_, obstacle_p4_, 1.);
      // line.addBrokenLine(obstacle_p4_, obstacle_p1_, 1.);
    }

    debug_visuals.publish();
  }

} // namespace Homotopy

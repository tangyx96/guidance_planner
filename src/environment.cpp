#include "guidance_planner/environment.h"

#include <guidance_planner/utils.h>

#include <ros_tools/math.h>

namespace GuidancePlanner
{

  // REGULAR ENVIRONMENT
  /// 普通环境的初始化钩子，当前无额外分配。环境内容在 LoadObstacles 时由调用方填充。
  void Environment::Init() {}

  /// 检查单点是否进入任一动态圆盘或违反任一静态半空间。动态中心取 round(k) 下标，要求预测覆盖查询时刻。
  /// 严格小于 radius+with_margin 即判动态碰撞，半空间用 Aᵀp>b 判碰撞。全部通过返回 false。
  bool Environment::InCollision(const SpaceTimePoint &point, double with_margin)
  {
    // 点检测使用 round(k) 查动态圆盘，距离阈值为 radius + with_margin。
    // 静态半空间另按 A^T p > b 判碰撞，这个裕量参数只作用于动态障碍。

    for (auto &obstacle : dynamic_obstacles_)
    {
      // Round the time index to the nearest integer
      if (RosTools::distance(obstacle.positions_[std::round(point.Time())], point.Pos()) < obstacle.radius_ + with_margin) // Note that the obstacle positions at k = 0 is the initial state
        return true;
    }

    for (auto &halfspace : static_obstacles_)
    {
      if (halfspace.A_.transpose() * point.Pos() > halfspace.b_)
        return true;
    }

    return false;
  }

  /// 拷贝完整动态预测与静态半空间，替换本轮环境数据。调用方负责令每个预测覆盖碰撞与可见性检查的时间范围。
  void Environment::LoadObstacles(const std::vector<Obstacle> &dynamic_obstacles, const std::vector<Halfspace> &static_obstacles)
  {

    dynamic_obstacles_ = dynamic_obstacles;
    static_obstacles_ = static_obstacles;
  }

  /// 从两个图节点提取时空位置并转发给点重载。返回值仅表示当前环境下这对点之间的可见性。
  bool Environment::IsVisible(const Node &a, const Node &b) { return IsVisible(a.point_, b.point_); }

  /// 时空可见性统一入口，当前直接返回 IsVisibleRayCast 的结果。建图和 UVD 比较都使用此入口。
  bool Environment::IsVisible(const SpaceTimePoint &point_one, const SpaceTimePoint &point_two) { return IsVisibleRayCast(point_one, point_two); }

  /// 把候选直线和障碍预测各段放在 (x,y,k) 中，逐段计算无限直线最近点参数再分别钳位到 [0,1]。
  /// 若对应点距离小于该动态障碍半径，立即返回 false。全部障碍段通过则可见。
  /// 此函数只读取动态预测，平行或退化段的分母未单独处理。
  bool Environment::IsVisibleRayCast(const SpaceTimePoint &point_one, const SpaceTimePoint &point_two)
  {
    // 在 (x,y,k) 中比较候选端点的直线和每个动态障碍的 N 段预测中心线。
    // 先求两条直线的最近点参数，再分别截断到 [0,1]，若距离小于半径则连线不可见。
    // 这里使用时间索引 k，检查范围是动态障碍与直线段。静态半空间由点碰撞入口处理。

    // Skip the search if the two points are close (assumes the points themselves are not in collision)
    // if (dynamic_obstacles_.size() > 0 && RosTools::dist(point_one.Pos(), point_two.Pos()) < 2. * dynamic_obstacles_[0].radius_)
    //   return true;

    /** @note raycast implementation: scales with horizon length */
    /*https: // math.stackexchange.com/questions/2213165/find-shortest-distance-between-lines-in-3d (second solution )*/
    Eigen::Vector3d a, b, c, d, e;
    double A;
    double dist;

    a = point_one.PosTime();
    b = (point_two - point_one).PosTime();

    for (auto &obstacle : dynamic_obstacles_)
    {
      if (obstacle.positions_.size() < 2)
        continue;
      for (int k = 0; k < Config::N; k++) // 每相邻两项预测构成一段，独立于 Homology 的常速度开关。
      {
        c = Eigen::Vector3d(obstacle.positions_[k](0), obstacle.positions_[k](1), k);
        d = Eigen::Vector3d(obstacle.positions_[k + 1](0), obstacle.positions_[k + 1](1), k + 1) - c;
        // c = Eigen::Vector3d(obstacle.positions_[0](0), obstacle.positions_[0](1), 0);
        // d = Eigen::Vector3d(obstacle.positions_.back()(0), obstacle.positions_.back()(1), Config::N) - c;

        e = a - c;

        A = -(b.dot(b) * d.dot(d) - std::pow(b.dot(d), 2.));

        double s = (-(b.dot(b)) * (d.dot(e)) + (b.dot(e)) * (d.dot(b))) / A;
        double t = ((d.dot(d)) * (b.dot(e)) - (d.dot(e)) * (d.dot(b))) / A;

        s = std::max(0., std::min(s, 1.));
        t = std::max(0., std::min(t, 1.));

        // std::cout << "s: " << s << ", t: " << t << std::endl;
        dist = (e + b * t - d * s).norm();

        // std::cout << "distance: " << dist << std::endl;

        if (dist < obstacle.radius_)
          return false;
      }
    }

    return true;
  }

  /** Spawn a line between a and b, take steps along the line, discretize the time axis and validate collisions */
  /// 备选可见性方法。沿归一化的时空差向量每 0.1 取一个内部采样点，用 InCollision 检查各点。
  /// 任一采样碰撞即返回 false，两端不评估。当前 IsVisible 实际绑定 RayCast。
  bool Environment::IsVisibleRaySampling(const SpaceTimePoint &point_one, const SpaceTimePoint &point_two)
  {
    /** @note stepwise implementation: scales with space which is suboptimal */
    double step_size = 0.1;

    SpaceTimePoint unit_vec = point_two - point_one;
    unit_vec.Normalize();                                                   // Line ab
    int num_steps = std::floor((point_two - point_one).Norm() / step_size); // Step size

    // SpaceTimePoint cur_vec = point_one;

    bool result = true;
    // #pragma omp parallel for num_threads(8)
    for (int i = 1; i < num_steps; i++) // Check collision for each step in the direction a->b
    {
      if (InCollision(SpaceTimePoint(SpaceTimePoint::Vector(point_one) + SpaceTimePoint::Vector(unit_vec) * (float)i * step_size)))
      {
        return false;
      }
    }
    return result;
  }

  /// 用整数 k 取动态中心并依次处理圆盘，必要时沿从中心到点的方向推出至 radius*(1+with_margin)。
  /// 投影结果原地写到 point。后一个圆盘可能改变前一次的结果，调用方可用 InCollision 复查。
  void Environment::ProjectToFreeSpace(Eigen::Vector2d &point, int k, double with_margin)
  {
    // 逐个圆盘径向推出位置。投影用乘法裕量 radius*(1+with_margin)，与 InCollision 的加法裕量不同。

    // Projecting in 2D from obstacles
    for (auto &obstacle : dynamic_obstacles_)
    {
      double dist = (obstacle.positions_[k] - point).norm();
      if (dist < obstacle.radius_ * (1. + with_margin))
        point = obstacle.positions_[k] + (point - obstacle.positions_[k]).normalized() * (obstacle.radius_ * (1. + with_margin));
    }

    for (auto &halfspace : static_obstacles_)
    {
      if (halfspace.A_.transpose() * point > halfspace.b_)
      {
        // Ax > b -> move x by b - Ax in direction of A (plus the margin)
        // point += halfspace.A_ * (-halfspace.b_ + halfspace.A_.transpose() * point + with_margin);
      }
    }
  }

  /// 从 point 提取平面位置和时间索引，按整数重载进行投影，然后把平面位置写回。
  /// 小数时刻调用整数重载时会截断，原时刻以及可能的航向分量会保留。
  void Environment::ProjectToFreeSpace(SpaceTimePoint &point, double with_margin)
  {
    // 底层重载接收 int k，这里转换时截断时间索引。更新的只有位置，原时间索引保持不变。

    Eigen::Vector2d new_pos = point.Pos();
    ProjectToFreeSpace(new_pos, point.Time(), with_margin);

    point.SetPos(new_pos);
  }

  /** Deprecated */
  /// 旧版二维可见性检查。用第一个点的整数时间索引冻结动态圆盘，将平面候选线与每个圆求交。
  /// 判别式非负且任一交点参数严格落在 (0,1) 内时返回 false。当前主入口使用时空 RayCast。
  bool Environment::IsVisible2D(const SpaceTimePoint &point_one, const SpaceTimePoint &point_two)
  {

    int k = point_one.Time();
    double hit_distance = 1.e9;

    const Eigen::Vector2d &a = point_one.Pos();
    const Eigen::Vector2d &b = point_two.Pos();

    double A, B, C, D;
    double lambda;

    for (auto &obstacle : dynamic_obstacles_)
    {
      const Eigen::Vector2d &c = obstacle.positions_[k]; // Circle origin

      // Intersect a line and a circle
      A = (a - b).dot(a - b);
      B = 2. * a.dot(b) + 2. * (b - a).dot(c) - 2. * b.dot(b);
      C = (b - c).dot(b - c) - obstacle.radius_ * obstacle.radius_;
      D = B * B - 4. * A * C;

      if (D >= 0) // If there are intersections
      {
        lambda = (-B - sqrt(D)) / (2 * A);

        // Check if there is an intersection before the end of the line
        if (lambda > 0. && lambda < 1.)
        {
          hit_distance = std::min(hit_distance, (lambda * b + (1. - lambda) * a - a).norm()); // Distance of line segment
          return false;                                                                       // Visibility is broken!
        }

        lambda = (-B + sqrt(D)) / (2 * A);

        // Check if there is an intersection before the end of the line
        if (lambda > 0. && lambda < 1.)
        {
          hit_distance = std::min(hit_distance, (lambda * b + (1. - lambda) * a - a).norm()); // Distance of line segment
          return false;                                                                       // Visibility is broken!
        }
      }
    }

    return true;
  }

  // GRIDDED ENVIRONMENT
  /// 将替代环境的障碍栅格初始化为 50 米乘 50 米，时间层按预测窗分配。
  void GriddedEnvironment::Init() { grid_.SetDimensions(50, 50); }

  /// 将栅格时间层数设为 N+1，以 max(0.5,obstacle_radius) 计算单元宽度和横纵单元数。
  /// 横纵尺寸发生变化才并行重新调整各层，并为每个单元预留存放障碍副本的空间。
  void GriddedEnvironment::ObstacleGrid::SetDimensions(double length, double width, double obstacle_radius)
  {
    grid_.resize(Config::N + 1); // + 1 to accomodate for the initial state

    // If the obstacle radius is larger, we should use a wider grid
    grid_size_ = 0.5;
    if (obstacle_radius > 0.5)
      grid_size_ = obstacle_radius;

    int new_size_x = std::ceil(length / grid_size_);
    int new_size_y = std::ceil(width / grid_size_);

    if (size_x_ == new_size_x && size_y_ == new_size_y) // Do not allocate if the size remained the same
      return;

    size_x_ = new_size_x;
    size_y_ = new_size_y;

#pragma omp parallel for num_threads(8)
    for (size_t k = 0; k < grid_.size(); k++)
    {
      // Initialize
      grid_[k].resize(size_x_);

      for (size_t i_x = 0; i_x < grid_[k].size(); i_x++)
      {
        grid_[k][i_x].resize(size_y_);
        for (size_t i_y = 0; i_y < grid_[k][i_x].size(); i_y++)
          grid_[k][i_x][i_y].reserve(2);
      }
    }
  }

  /// 以传入位置为栅格中心，减去两方向的半宽得到左下原点。转换坐标时以这个原点为零。
  void GriddedEnvironment::ObstacleGrid::SetOrigin(const Eigen::Vector2d &pos)
  {
    // Place the grid with the robot in the center
    origin_ = Eigen::Vector2d(pos(0) - (double)size_x_ * grid_size_ / 2., pos(1) - (double)size_y_ * grid_size_ / 2.);
  }

  /// 并行遍历时间层，将各网格单元记录的障碍列表清空。栅格维度和原点随后仍可复用。
  void GriddedEnvironment::ObstacleGrid::Clear()
  {
#pragma omp parallel for num_threads(8)
    for (size_t k = 0; k < grid_.size(); k++)
    {
      for (size_t i_x = 0; i_x < grid_[k].size(); i_x++)
      {
        for (size_t i_y = 0; i_y < grid_[k][i_x].size(); i_y++)
          grid_[k][i_x][i_y].clear();
      }
    }
  }

  /// 按障碍中心换算单元索引，把该时刻的障碍副本插入中心格及周围 3×3 区域中有效的格子。
  /// 跳过平面越界的单元，调用方须提供有效时间层 k。
  void GriddedEnvironment::ObstacleGrid::InsertObstacle(int k, const SingleObstacle &obstacle)
  {
    int i_x, i_y;
    GetGridIndices(obstacle.position, i_x, i_y);

    // Add the obstacle in all neighbouring cells
#pragma omp parallel for num_threads(8)
    for (int i = -1; i <= 1; i++)
    {
      for (int j = -1; j <= 1; j++)
      {
        int this_i_x = i_x + i;
        int this_i_y = i_y + j;

        // If the grid cell exists, add the obstacle
        if (!OutOfGridBounds(this_i_x, this_i_y))
          grid_[k][this_i_x][this_i_y].emplace_back(obstacle);
      }
    }
  }

  /// 按 point 平面位置和 round(k) 查询某个单元的局部障碍列表，并返回容器引用。
  /// 栅格未分配或平面索引越界时返回空列表引用。时间索引须有效。
  std::vector<GriddedEnvironment::SingleObstacle> &GriddedEnvironment::ObstacleGrid::ObstaclesAt(const SpaceTimePoint &point)
  {
    if (grid_.size() == 0)
      return empty_obstacle_list_;

    int i_x, i_y;
    GetGridIndices(point.Pos(), i_x, i_y);

    if (OutOfGridBounds(i_x, i_y))
      return empty_obstacle_list_;

    return grid_[std::round(point.Time())][i_x][i_y]; // Return the list of obstacles at this grid index
  }

  /// 打印已分配栅格的时间层、横向和纵向单元数。读取首层与首列前要求栅格已初始化且非空。
  void GriddedEnvironment::ObstacleGrid::Print()
  {
    std::cout << "Grid: [" << grid_.size() << " x " << grid_[0].size() << " x " << grid_[0][0].size() << "]" << std::endl;
  }

  /// 判断两个平面单元索引是否越界。有效范围分别是 [0,size_x_) 和 [0,size_y_)。
  bool GriddedEnvironment::ObstacleGrid::OutOfGridBounds(int i_x, int i_y)
  {
    return i_x < 0 || i_x >= size_x_ || i_y < 0 || i_y >= size_y_; // If it is outside the grid
  }

  /// 先减去栅格原点，再除以单元宽度并向下取整，将两个索引写入输出参数。越界判断由调用方执行。
  void GriddedEnvironment::ObstacleGrid::GetGridIndices(const Eigen::Vector2d &pos, int &i_x_out, int &i_y_out)
  {
    // Find the grid index
    i_x_out = std::floor((pos(0) - origin_(0)) / grid_size_);
    i_y_out = std::floor((pos(1) - origin_(1)) / grid_size_);
  }

  /// 查询 point 所在栅格单元的局部动态障碍，按距离与 radius+with_margin 检查碰撞。
  /// 随后遍历静态半空间并检查允许侧，与普通环境的区别在于动态障碍候选来自当前格子。
  bool GriddedEnvironment::InCollision(const SpaceTimePoint &point, double with_margin)
  {
    const std::vector<SingleObstacle> &cur_grid_obstacles = grid_.ObstaclesAt(point);
    // std::cout << "number of obstacles there: " << cur_grid_obstacles.size() << std::endl;

    for (auto &obstacle : cur_grid_obstacles)
    {
      if (RosTools::distance(obstacle.position, point.Pos()) <
          obstacle.radius + with_margin) // Note that the obstacle positions at k = 0 is the initial state
        return true;
    }

    for (auto &halfspace : static_obstacles_)
    {
      if (halfspace.A_.transpose() * point.Pos() > halfspace.b_)
        return true;
    }

    return false;
  }

  /// 调用基类保存本轮障碍，从首个动态障碍半径或缺省值确定 50×50 米栅格，并清空旧占用。
  /// 对 k=0..N 的每项动态预测插入对应时间层，使点碰撞可只查附近单元。
  void GriddedEnvironment::LoadObstacles(const std::vector<Obstacle> &dynamic_obstacles, const std::vector<Halfspace> &static_obstacles)
  {
    Environment::LoadObstacles(dynamic_obstacles, static_obstacles);

    if (dynamic_obstacles_.size() > 0)
      grid_.SetDimensions(50, 50, dynamic_obstacles_[0].radius_);
    else
      grid_.SetDimensions(50, 50, 0.5);
    grid_.Clear();

    for (auto &obstacle : dynamic_obstacles_)
    {
      for (int k = 0; k < Config::N + 1; k++)
        grid_.InsertObstacle((int)k, SingleObstacle(obstacle.positions_[k], obstacle.radius_));
    }
  }

} // namespace Homotopy
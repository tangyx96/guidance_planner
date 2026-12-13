#include <rclcpp/rclcpp.hpp>

#include <guidance_planner/global_guidance.h>

#include <ros_tools/ros2_wrappers.h>
#include <ros_tools/visuals.h>
#include <ros_tools/profiling.h>

#include <string>
#include <stdexcept>

using namespace GuidancePlanner;

// config_ 借用 main 中 guidance 持有的配置。replan_ 只控制本地显示循环的退出。
Config *config_;
bool replan_ = false;

// 障碍场景由这里的字符串决定，main 将 "Random" 以外的值交给手工场景。
std::string obstacle_source = "Random";
// std::string obstacle_source = "Manual";

/**
 * @brief 用两条固定的运动轨迹替换本轮动态障碍，展示 Obstacle 的两种输入形式。
 * @param[out] obstacles 调用方的障碍容器。旧元素先清空，再加入 ID 为 0 和 1 的两个圆盘。
 *
 * 障碍 0 传入初始中心与二维速度，由构造函数生成预测。障碍 1 由调用方逐步填入预测中心。
 * 两者的 positions_[0] 均表示本轮规划开始时的中心，此后第 k 项对应 t=k*DT，共有 N+1 项。
 * 这个函数依赖 GlobalGuidance 初始化出的 N 与 DT。每次调用都从相同初态重建场景，便于复查规划结果。
 */
void ManualObstacles(std::vector<GuidancePlanner::Obstacle> &obstacles)
{
    obstacles.clear();

    // 构造参数依次为 ID、初始中心、平面速度、预测步长、未来步数和半径。
    // 当前障碍从 (2.5, 2) 沿负 y 方向以 1 m/s 移动，k 时刻的中心为 (2.5, 2-k*DT)。
    // obstacles.emplace_back(0, Eigen::Vector2d(3.5, -2), Eigen::Vector2d(0, 1.0), Config::DT, Config::N, 0.5);
    obstacles.emplace_back(0, Eigen::Vector2d(2.5, 2), Eigen::Vector2d(0, -1.0), Config::DT, Config::N, 0.5);

    // 显式预测接口也适用于变速或转向的预测。本例从 (3.5, -2) 出发，每步沿正 y 移动 DT 米。
    // 循环含 k=0 和 k=N。第 0 项先放当前观测，其余项基于上一中心和一步位移递推。
    std::vector<Eigen::Vector2d> positions;
    for (int k = 0; k < Config::N + 1; k++)
    {
        if (k == 0)
            positions.emplace_back(3.5, -2);
        else
            positions.emplace_back(positions[k - 1] + Eigen::Vector2d(0., 1.) * Config::DT);
    }
    // 预测数组已经构造完成，Obstacle 直接保存这组中心以及整段预测共用的 0.5 米半径。
    obstacles.emplace_back(1, positions, 0.5);
}

/**
 * @brief 为一次独立的示例规划生成六个随机动态障碍。
 * @param[out] obstacles 调用方的障碍容器。旧元素被清空，新障碍的编号依次为 0 至 5。
 *
 * 在同一个平面矩形内随机抽取起点和方向参考点，用归一化的位移向量作为速度。
 * 非零位移对应 1 m/s 的速度，预测按 p[k]=start+k*DT*vel 外推到 k=N。
 * 参考点只决定速度方向。预测持续时间由 N*DT 决定，经过参考点后也会继续按该速度外推。
 * 此函数为每次规划重新生成场景。相邻两轮中的相同 ID 只代表相同数组编号，位置和方向可能不同。
 */
void RandomizeObstacles(std::vector<GuidancePlanner::Obstacle> &obstacles)
{
    obstacles.clear();
    RosTools::RandomGenerator obstacle_randomizer;
    for (int i = 0; i < 6; i++)
    {
        // 两个坐标分别抽样。x 由 2+6U 生成，y 由 -4+8U 生成，位置范围约为 [2,8]×[-4,4] 米。
        Eigen::Vector2d start(2.0 + obstacle_randomizer.Double() * 6.0, -4. + 8. * obstacle_randomizer.Double());
        Eigen::Vector2d goal(2.0 + obstacle_randomizer.Double() * 6.0, -4. + 8. * obstacle_randomizer.Double());
        // 归一化消去两点间距离，只保留方向。代码直接交给 Eigen 处理，没有为两点重合重新抽样。
        Eigen::Vector2d vel = (goal - start).normalized();

        // 固定圆盘半径为 0.5 米，构造时用当前规划器设置的 DT 和 N 生成统一时间网格。
        obstacles.emplace_back(i, start, vel, Config::DT, Config::N, 0.5);
    }
}

/**
 * @brief 运行 ROS2 引导规划示例，在模拟障碍场景中计算、打印并显示候选轨迹。
 * @param argc 命令行参数数量，由 rclcpp::init 使用。
 * @param argv 命令行参数，可包含 ROS2 参数配置和重映射设置。
 * @return 退出 ROS2 循环并结束性能记录后，本示例返回固定状态 1。
 *
 * 先登记节点指针，让 GlobalGuidance 能读取 ROS2 参数并建立规划器。然后设置固定起点、
 * 静态半空间以及目标来源。外层循环每次装载一份新障碍预测并调用 Update 规划一轮。
 * 内层循环重复发布当前结果，运行节点回调，并等待示例参数 replan 或持续重规划开关。
 * 该示例读取和发布规划结果，控制执行由使用引导轨迹的上层模块负责。
 */
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("guidance_example");

    // Config 构造时借助已登记的 ROS2 节点读取参数，故先登记节点再构造 GlobalGuidance。
    // VISUALS 同样需要此节点来建立供 RViz 订阅的可视化发布器。
    STATIC_NODE_POINTER.init(node.get());
    VISUALS.init(node.get());

    // 把后续规划的性能事件记录在同一个 profiling 会话中。
    RosTools::Instrumentor::Get().BeginSession("guidance_planner");

    RCLCPP_INFO(node->get_logger(), "Starting Guidance Planner Example");

    GlobalGuidance guidance;
    config_ = guidance.GetConfig(); // 借用配置指针，内层循环用它读取持续重规划开关。

    // replan 是一次性的示例触发参数。example_rate 是内层显示及回调轮询频率，单位为 Hz。
    // 预测步长由规划参数 T/N 决定，节点传播周期由 clock_frequency 决定。
    node->declare_parameter("replan", false);
    node->declare_parameter("example_rate", 1.);

    // 动态障碍容器留给外层循环逐轮填充。静态边界与示例起点在各次规划间复用。
    RCLCPP_INFO(node->get_logger(), "Preparing Obstacles");
    std::vector<Obstacle> obstacles;

    // 静态约束的允许侧为 Aᵀp ≤ b。两条约束共同限定 -10 ≤ y ≤ 10 米。
    std::vector<GuidancePlanner::Halfspace> static_obstacles;
    static_obstacles.emplace_back(Eigen::Vector2d(0., 1.), 10.);  // y <= 10 (corridor)
    static_obstacles.emplace_back(Eigen::Vector2d(0., -1.), 10.); // y >= -10 (corridor)

    // 起点是原点，航向为 0 弧度，初速为 2 m/s。SetStart 会按航向将标量速度换成二维速度向量。
    guidance.SetStart(Eigen::Vector2d(0., 0.), 0., 2.);

    // 两种目标输入经同一个规划入口处理。参考线分支生成终端网格，显式分支直接给终点和代价。
    bool use_reference_path = true;
    if (use_reference_path)
    {
        // 在 y=0 上给出一列控制点构建参考样条。采样沿参考线纵向参数和法向偏移进行。
        std::vector<double> xx, yy;
        xx = {0., 2., 4., 6., 8., 10.};
        yy = {0., 0., 0., 0., 0., 0.};
        std::shared_ptr<RosTools::Spline2D> reference_path = std::make_shared<RosTools::Spline2D>(xx, yy);

        double distance_on_spline = 0.; // 从参考线起点开始布置候选终点。
        double road_width = 6.;         // 参考线采样及目标网格的总宽度，左右各 3 米。
        // LoadReferencePath 按预测时长和参考速度生成终端位置、目标代价，并把 PRM 采样切换到该走廊。
        // 此走廊决定取样与摆放目标的范围。上面定义的静态半空间仍是规划器的静态约束输入。
        guidance.LoadReferencePath(distance_on_spline, reference_path, road_width);
    }
    else
    {
        // 两个手工目标代价相同，都将作为 k=N 的终点候选。使用此分支时保留规划器初始的均匀采样设置。
        std::vector<Goal> goals;
        goals.emplace_back(Eigen::Vector2d(6., 0.), 1.); // x = 6, y = 0, cost = 1
        goals.emplace_back(Eigen::Vector2d(8., 0.), 1.); // x = 8, y = 0, cost = 1
        guidance.SetGoals(goals);
    }

    // Rate 在进入循环前读取一次 example_rate。外层每次只求解一轮，计算开始时刻由内层退出条件决定。
    rclcpp::Rate rate(node->get_parameter("example_rate").as_double());
    while (rclcpp::ok())
    {
        RCLCPP_WARN(node->get_logger(), "Updating Guidance");
        // 每轮重建预测数组。手工模式便于重复测试同一场景，随机模式用于观察不同障碍组合。
        if (obstacle_source == "Random")
            RandomizeObstacles(obstacles);
        else
            ManualObstacles(obstacles);

        rclcpp::spin_some(node); // 进入同步规划前处理当前可执行的 ROS2 回调。

        // 示例只刷新障碍。接入实车时，可在同一位置用最新里程计和参考线更新起点与目标。
        // 动态障碍按 k=0..N 提供中心预测，静态障碍在各轮使用同一组半空间。
        guidance.LoadObstacles(obstacles, static_obstacles);

        // Update 完成建图、路径搜索、拓扑去重、样条拟合和跨轮类别匹配，并替换本轮输出。
        guidance.Update();

        // Succeeded 读取本轮是否有输出。只在输出非空时访问下标 0，避免读到占位轨迹。
        bool success = guidance.Succeeded();
        if (success)
        {
            RCLCPP_INFO_STREAM(node->get_logger(), "Guidance planner found: " << guidance.NumberOfGuidanceTrajectories() << " trajectories");
            // 下标 0 是当前候选顺序中的默认首选，拓扑类别 ID 是输出对象上的另一个字段。
            CubicSpline3D &guidance_spline = guidance.GetGuidanceTrajectory(0).spline;
            RCLCPP_INFO(node->get_logger(), "[Best Trajectory]");

            // 时间样条输入 t 的单位为秒。日志每隔四个预测步查询一次中心位置，到达 N*DT 前结束。
            RosTools::Spline2D guidance_trajectory = guidance_spline.GetTrajectory();
            for (double t = 0; t < Config::N * Config::DT; t += 4 * Config::DT)
            {
                Eigen::Vector2d pos = guidance_trajectory.getPoint(t);
                RCLCPP_INFO_STREAM(node->get_logger(), "\t[t = " << t << "]: (" << pos(0) << ", " << pos(1) << ")");
            }
            // 同一条样条还提供按沿线累计距离参数化的几何路径，可供下游以 s 查询平面位置。
            RosTools::Spline2D guidance_path = guidance_spline.GetPath();

            // 下面是旧版选中轨迹反馈示意。当前 GlobalGuidance 提供 OverrideSelectedTrajectory，
            // 参数为实际执行轨迹的拓扑类别 ID，用于更新下一轮跨帧匹配的选中标记。
            // int used_trajectory_id = guidance.GetUsedTrajectory()
            // guidance.SetUsedTrajectory(int spline_id);
        }
        else
        {
            // 没有轨迹时只记录本轮搜索结果，随后仍可显示障碍和建图情况并等待下一轮。
            RCLCPP_WARN(node->get_logger(), "\tGuidance planner found no trajectories that reach any of the goals!");
        }

        // 每轮重新等待触发。这个本地标志与节点上由外部设置的 replan 参数分别保存。
        replan_ = false;

        // 内层复用本轮结果，直到 ROS2 停止或任一重规划条件成立。
        while (rclcpp::ok() && !replan_)
        {
            replan_ = node->get_parameter("replan").as_bool(); // 读取本轮的手动重规划请求。

            // 按当前配置发布障碍、PRM 图和输出轨迹。持续重规划开启时，本次发布后便准备进入下一轮。
            guidance.Visualize();
            if (config_->debug_continuous_replanning_)
                replan_ = true;

            // 即使此轮已触发重规划，仍处理一次回调并执行频率控制，再重新检查 while 条件。
            rclcpp::spin_some(node);
            rate.sleep();
        }
        // 消费一次性参数，避免同一个 true 在下一轮被再次当成新请求。
        node->set_parameter(rclcpp::Parameter("replan", false));
    }

    RosTools::Instrumentor::Get().EndSession();

    return 1;
}
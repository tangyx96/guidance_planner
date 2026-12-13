#include <guidance_planner/learning_guidance.h>

#include <guidance_planner/ObstacleMSG.h>
#include <guidance_planner/TrajectoryMSG.h>
#include <guidance_planner/RightAvoidanceMSG.h>

namespace GuidancePlanner
{
    /// 创建学习排序辅助对象。历史容器从空开始，ROS 服务客户端由 Init 在节点可用后建立。
    LearningGuidance::LearningGuidance() {}

    /// 利用传入 ROS1 NodeHandle 建立 /select_guidance 服务客户端，供后续请求学习评分。
    void LearningGuidance::Init(ros::NodeHandle &nh)
    {
        /* Initialize service client */
        select_guidance_client_ = nh.serviceClient<guidance_planner::select_guidance>("/select_guidance");
    }

    /// 用已有客户端同步发送 srv，ROS 在同一对象上填写响应。返回服务调用状态。
    /// 服务请求的数据构造由调用方负责，调用前需初始化客户端。
    bool LearningGuidance::CallServer(guidance_planner::select_guidance &srv)
    {
        return select_guidance_client_.call(srv);
    }

    /// 将机器人位置、航向和速度按当前 ROS 时间记录到历史缓冲。首次或距上次有效记录超过 0.09 秒时追加。
    /// 追加前按 2.8 秒窗口删除较早的记录，同时保留可覆盖窗口边界的旧样点。
    void LearningGuidance::SetStart(const Eigen::Vector2d &start, const double orientation, const double velocity)
    {
        ros::Time timestamp = ros::Time::now();

        if (poses_list_.size() == 0 || (timestamp > poses_list_.back().timestamp && (timestamp - poses_list_.back().timestamp).toSec() > 0.09))
        {
            // Trained with a history of 2.8 s
            while (poses_list_.size() > 1 && (timestamp - poses_list_[1].timestamp >= ros::Duration(2.8)))
            {
                // Erase the first (oldest) position
                poses_list_.erase(poses_list_.begin());
            }
            PoseInfo pose_new;
            pose_new.orientation = orientation;
            pose_new.position = start;
            pose_new.timestamp = timestamp;
            pose_new.velocity = velocity;
            poses_list_.push_back(pose_new);
        }
    }

    /// 拷贝当前动态预测，按障碍 ID 创建或更新历史，使用各预测的首项作为现时中心。
    /// 更新已有障碍时使用 0.09 秒的采样间隔和 2.8 秒的历史窗口，并清除本轮消失的 ID。
    /// 两份障碍数组最后按 ID 降序排列，便于对应历史与当前预测。
    void LearningGuidance::LoadObstacles(const std::vector<Obstacle> &obstacles, const std::vector<Halfspace> &static_obstacles)
    {
        obstacles_ = obstacles; // Local copy

        ros::Time timestamp = ros::Time::now();
        // Iterate over the current obstacles
        for (const auto &currentObstacle : obstacles)
        {
            // 以障碍 ID 查找其历史轨迹。历史数组顺序可以在帧间变化，索引不充当 ID。
            auto it = std::find_if(previous_obstacles_list_.begin(), previous_obstacles_list_.end(),
                                   [&](const ObstacleInfo &o)
                                   {
                                       return o.id_ == currentObstacle.id_;
                                   });
            // If the obstacle doesn't exist in the original vector, add it
            if (it == previous_obstacles_list_.end())
            {
                ObstacleInfo obs_new;
                obs_new.id_ = currentObstacle.id_;
                obs_new.radius_ = currentObstacle.radius_;
                PositionTime pos_new;
                pos_new.timestamp = timestamp;
                pos_new.position = currentObstacle.positions_[0];
                obs_new.positions_.push_back(pos_new);
                previous_obstacles_list_.push_back(obs_new);
            }
            // Update the positions of the existing obstacle
            else
            {
                // Check time interval and how many to store
                // ROS_INFO_STREAM("Obstacle id: " << it->id_ << ". Timestamp: " << timestamp);
                if (timestamp > it->positions_.back().timestamp && (timestamp - it->positions_.back().timestamp).toSec() > 0.09)
                {
                    while (it->positions_.size() > 1 && (timestamp - it->positions_[1].timestamp >= ros::Duration(2.8)))
                    {
                        // Erase the first (oldest) position
                        it->positions_.erase(it->positions_.begin());
                    }
                    PositionTime pos_new;
                    pos_new.timestamp = timestamp;
                    pos_new.position = currentObstacle.positions_[0];
                    it->positions_.push_back(pos_new);
                }
                // if (it->id_ == 0){
                //   ROS_INFO_STREAM("-----------------Obstacle 0--------------------");
                //   for (size_t i_time = 0; i_time<it->positions_.size(); i_time++){
                //     ROS_INFO_STREAM("Obstacle i: " << i_time << ". Timestamp: " << it->positions_[i_time].timestamp);
                //   }
                // }
            }
        }

        // 删除谓词仅在某个历史障碍 ID 未出现在本轮障碍列表时返回 true。
        previous_obstacles_list_.erase(std::remove_if(previous_obstacles_list_.begin(), previous_obstacles_list_.end(),
                                                      [&](const ObstacleInfo &o)
                                                      {
                                                          // 当前列表中任意同 ID 的障碍均证明该历史项仍有效。
                                                          auto it = std::find_if(obstacles.begin(), obstacles.end(),
                                                                                 [&](const Obstacle &co)
                                                                                 {
                                                                                     return co.id_ == o.id_;
                                                                                 });
                                                          return it == obstacles.end();
                                                      }),
                                       previous_obstacles_list_.end());
        // 两个比较器都按 ID 降序，保证当前预测和历史位置使用同一种顺序。
        std::sort(obstacles_.begin(), obstacles_.end(),
                  [&](const GuidancePlanner::Obstacle &a, const GuidancePlanner::Obstacle &b) -> bool
                  {
                      return a.id_ > b.id_;
                  });
        std::sort(previous_obstacles_list_.begin(), previous_obstacles_list_.end(),
                  [&](const ObstacleInfo &a, const ObstacleInfo &b) -> bool
                  {
                      return a.id_ > b.id_;
                  });
    }

}
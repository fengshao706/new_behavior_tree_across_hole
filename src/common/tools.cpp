//
// Created by root on 2026/5/10.
//
#include "common/tools.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <angles/angles.h>

namespace tools
{
  CmdTools::CmdTools(ros::NodeHandle& nh, BT::Blackboard& blackboard, perception::TfAccessor& tf_accessor)
    : blackboard_(blackboard), tf_accessor_(tf_accessor)
  {
    senders_ = std::make_unique<Senders>();
    ros::NodeHandle chassis_nh(nh, "chassis");
    senders_->chassis_command_sender_ = std::make_unique<rm_common::ChassisCommandSender>(chassis_nh);
    ros::NodeHandle vel_nh(nh, "vel");
    senders_->vel_2d_command_sender_ = std::make_unique<rm_common::Vel2DCommandSender>(vel_nh);
    ros::NodeHandle gimbal_nh(nh, "gimbal");
    senders_->gimbal_command_sender_ = std::make_unique<rm_common::GimbalCommandSender>(gimbal_nh);
    if (!gimbal_nh.getParam("zipped_roll_position", zipped_roll_position_))
      ROS_ERROR("Gimbal zipped_roll_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("zipped_pitch_position", zipped_pitch_position_))
      ROS_ERROR("Gimbal zipped_pitch_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("zipped_yaw_position", zipped_yaw_position_))
      ROS_ERROR("Gimbal zipped_yaw_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("zipped_base_yaw_position", zipped_base_yaw_position_))
      ROS_ERROR("Gimbal zipped_base_yaw_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("unzipped_roll_position", unzipped_roll_position_))
      ROS_ERROR("Gimbal unzipped_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("unzipped_pitch_position", unzipped_pitch_position_))
      ROS_ERROR("Gimbal unzipped_pitch_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("unzipped_yaw_position", unzipped_yaw_position_))
      ROS_ERROR("Gimbal unzipped_yaw_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    if (!gimbal_nh.getParam("unzipped_base_yaw_position", unzipped_base_yaw_position_))
      ROS_ERROR("Gimbal unzipped_base_yaw_position no defined (namespace: %s)", gimbal_nh.getNamespace().c_str());
    gimbal_nh.param("pose_tolerance", pose_tolerance_, 0.05);
    ros::NodeHandle shooter_nh(nh, "switcher");
    senders_->shooter_command_sender_ = std::make_unique<rm_common::ShooterCommandSender>(shooter_nh);
    dClient_ = std::make_unique<dynamic_reconfigure::Client<global_planner::GlobalPlannerConfig>>(
      "/move_base_flex/GlobalPlanner");

    ros::NodeHandle yaw_nh(nh, "yaw");
    yaw_nh.getParam("acc", yaw_acc_);
    ros::NodeHandle pitch_nh(nh, "pitch");
    pitch_nh.getParam("acc", pitch_acc_);
    double pitch_angle_min{};
    double pitch_angle_max{};
    pitch_nh.getParam("min_pitch_angle", pitch_angle_min);
    pitch_nh.getParam("max_pitch_angle", pitch_angle_max);
    ramp_yaw_ = new RampFilter<double>(yaw_acc_, 0.01);
    ramp_pitch_ = new RampFilter<double>(pitch_acc_, 0.01);
    if (!yaw_pid_.init(ros::NodeHandle(yaw_nh, "pid")))
      ROS_WARN("yaw pid has not define.");
  }

  CmdTools::Senders* CmdTools::getSenders() const
  {
    return senders_.get();
  }

  auto CmdTools::getDClient() const
  {
    return dClient_.get();
  }

  double CmdTools::getYawDirect() const
  {
    return yaw_direct_;
  }

  void CmdTools::setYawDirect(double yaw_direct)
  {
    yaw_direct_ = yaw_direct;
  }

  void CmdTools::yawPidCompute(const double angle)
  {
    double cmd = yaw_pid_.computeCommand(angle, ros::Duration(0.01));
    /*if (cmd > 0.5)
      cmd = std::copysign(0.5, cmd);
    if (cmd < -0.5)
      cmd = std::copysign(-0.5, cmd);*/
    yaw_direct_ = smoothlyYawOutput(cmd);
  }

  double CmdTools::smoothlyYawOutput(const double cmd)
  {
    ramp_yaw_->setAcc(yaw_acc_);
    ramp_yaw_->input(cmd);
    return ramp_yaw_->output();
  }

  double CmdTools::smoothlyPitchOutput(const double cmd)
  {
    ramp_pitch_->setAcc(pitch_acc_);
    ramp_pitch_->input(cmd);
    return ramp_pitch_->output();
  }

  void CmdTools::sendGimbalTrajTo(double yaw, double pitch)
  {
    if (getIsZipped() == true)
    {
      setRollUnzipped();
      return;
    }
    senders_->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
    senders_->gimbal_command_sender_->setGimbalTrajFrameId("odom");
    senders_->gimbal_command_sender_->setGimbalTraj(yaw, pitch);
    senders_->gimbal_command_sender_->sendCommand(ros::Time::now());
  }

  void CmdTools::setRollZipped()
  {
    senders_->gimbal_command_sender_->setGimbalPose(zipped_pitch_position_, zipped_yaw_position_,
                                                     zipped_base_yaw_position_, zipped_roll_position_);
    senders_->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::POSE);
    senders_->gimbal_command_sender_->sendCommand(ros::Time::now());
    is_zipped_ = true;
  }

  bool CmdTools::setRollUnzipped()
  {
    senders_->gimbal_command_sender_->setGimbalPose(unzipped_pitch_position_, unzipped_yaw_position_,
                                                     unzipped_base_yaw_position_, unzipped_roll_position_);
    senders_->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::POSE);
    senders_->gimbal_command_sender_->sendCommand(ros::Time::now());
    try
    {
      using frame = perception::TfAccessor::FrameId;
      double roll_pos{}, pitch_pos{}, yaw_pos{}, base_yaw_pos{}, tmp_roll{}, tmp_pitch{}, tmp_yaw{};
      quatToRPY(tf_accessor_.getTfTransform(frame::BASE_LINK, frame::BASE_YAW).transform.rotation, tmp_roll, tmp_pitch,
                base_yaw_pos);
      quatToRPY(tf_accessor_.getTfTransform(frame::BASE_YAW, frame::ROLL).transform.rotation, roll_pos, tmp_pitch,
                tmp_yaw);
      quatToRPY(tf_accessor_.getTfTransform(frame::ROLL, frame::YAW).transform.rotation, tmp_roll, tmp_pitch, yaw_pos);
      quatToRPY(tf_accessor_.getTfTransform(frame::YAW, frame::PITCH).transform.rotation, tmp_roll, pitch_pos, tmp_yaw);

      if (std::fabs(angles::shortest_angular_distance(roll_pos, unzipped_roll_position_)) < pose_tolerance_ &&
             std::fabs(angles::shortest_angular_distance(pitch_pos, unzipped_pitch_position_)) < pose_tolerance_ &&
             std::fabs(angles::shortest_angular_distance(yaw_pos, unzipped_yaw_position_)) < pose_tolerance_ &&
             std::fabs(angles::shortest_angular_distance(base_yaw_pos, unzipped_base_yaw_position_)) < pose_tolerance_)
      {
        is_zipped_ = false;
        return true;
      }
      return false;
    }
    catch (const tf2::TransformException& ex)
    {
      ROS_WARN_THROTTLE(0.5, "[CmdTools] setRollUnzipped can not get tf: %s", ex.what());
      return false;
    }
  }

  bool CmdTools::getIsZipped()
  {
    return is_zipped_;
  }

  PlannerTools::PlannerTools(ros::NodeHandle& bt_nh) : ServiceCallerBase<rm_msgs::SetLimitVel>(bt_nh, "/set_limit_vel"),
                                                       ServiceCallerBase<rm_msgs::EnableGyro>(bt_nh, "/enable_gyro"),
                                                       ServiceCallerBase<rm_msgs::EnableYawHold>(
                                                         bt_nh, "/move_base_flex/enable_yaw_hold")
  {
  }

  void PlannerTools::setLimitVelAndSlideWindow(const float& limit_vel, const float& slide_window)
  {
    SetLimitVelBase::service_.request.limit_vel = limit_vel;
    SetLimitVelBase::service_.request.slide_window = slide_window;
    SetLimitVelBase::callService();
  }

  double PlannerTools::getLimitVel()
  {
    return SetLimitVelBase::service_.response.current_limit_vel;
  }

  double PlannerTools::getSlideWindow()
  {
    return SetLimitVelBase::service_.response.current_slide_window;
  }

  void PlannerTools::setGyroSpeed(const float& gyro_speed)
  {
    EnableGyroBase::service_.request.gyro_speed = gyro_speed;
    EnableGyroBase::callService();
  }

  bool PlannerTools::isGyro()
  {
    return EnableGyroBase::service_.response.is_gyro;
  }

  void PlannerTools::setYawHold(const bool enable, const double target_yaw)
  {
    EnableYawHoldBase::service_.request.enable = enable;
    EnableYawHoldBase::service_.request.target_yaw = target_yaw;
    EnableYawHoldBase::callService();
  }

  geometry_msgs::PoseStamped getZonesPosition(const std::string& area_name, BT::Blackboard& blackboard,
                                              int& last_patrol_position_index, bool sequential_patrol_enable,
                                              bool& is_complete)
  {
    auto all_zones = blackboard.get<std::unordered_map<
      std::string, std::vector<geometry_msgs::PoseStamped>>>("all_zones");

    std::vector<geometry_msgs::PoseStamped> points = all_zones[area_name];

    if (last_patrol_position_index == points.size() - 2) //当下标到了区域点最多的情况，为防止溢出，就将其赋值为-1
    {
      is_complete = true;
    }
    if (sequential_patrol_enable == true)
    {
      last_patrol_position_index = ((last_patrol_position_index + 1) % points.size());
      return points[last_patrol_position_index];
    }
    else
    {
      unsigned int rand_index = (rand() % points.size());
      return points[rand_index];
    }
  }

  MiniMapTools::MiniMapTools(BT::Blackboard& blackboard, perception::Publisher& publisher,
                             perception::Subscriber& subscriber) : blackboard_(blackboard), publisher_(publisher),
                                                                   subscriber_(subscriber) //用于构造旋转矩阵
  {
    std::vector<double> minimap2map;
    if (!blackboard_.get<std::vector<double>>("minimap2map", minimap2map))
    {
      ROS_ERROR("BT can not access key name [minimap2map] , default value is zero");
      minimap2map.emplace_back(0);
      minimap2map.emplace_back(0);
      minimap2map.emplace_back(0);
    }
    minimap2world_.setOrigin(tf2::Vector3(minimap2map[0], minimap2map[1], 0));
    tf2::Quaternion quaternion;
    quaternion.setRPY(0, 0, minimap2map[2]);
    minimap2world_.setRotation(quaternion);
  }

  void MiniMapTools::pathTransform(const nav_msgs::Path& goal_path, rm_msgs::MapSentryData* map_sentry_data)
  // 首先括号里代表着要初始化的两个成员变量，函数实现了将路径
  // (goal_path) 转换为某种格式，并存储到 map_sentry_data
  {
    // 注意这里的map_sentry_data是一个指针，只有访问指针下面的成员采用->符号
    map_sentry_data->stamp =
      goal_path.header.stamp; // 将 goal_path 的时间戳 (goal_path.header.stamp) 赋值给 map_sentry_data 的 stamp 字段
    int sentry_intention;
    if (!blackboard_.get<int>("sentry_intention", sentry_intention))
    {
      sentry_intention = static_cast<int>(types::SentryIntention::MoveToTheTargetPoint); //赋予默认值为3
      ROS_ERROR(
        "BT can not access key name [sentry_intention] , default value is types::ControlState::MoveToTheTargetPoint");
    }
    map_sentry_data->intention = sentry_intention; // 将当前的控制状态保存到目标数据的 intention（意图）字段中
    int num = 0; // num: 初始化路径点的计数器，标记当前处理的是路径中的第几个点；
    int step = ceil(goal_path.poses.size() / 10.0); // step: 计算路径的采样间隔，将路径点数等分为 10 段 ； ceil(...):
    // 使用 ceil 函数向上取整，确保步长为整数且至少为 1
    for (const auto& goal : goal_path.poses) // 遍历路径中的每一个点
    {
      if (step != 0)
      {
        if (num == 0)
          pathPointTransform(map_sentry_data, goal, num / step - 1, true);
        else if (num % step == 0)
          pathPointTransform(map_sentry_data, goal, num / step - 1, false);
      }
      num = num + 1; // 更新点的计数器，处理下一个路径点
    }
  }

  void MiniMapTools::pathPointTransform(rm_msgs::MapSentryData* map_sentry_data, const geometry_msgs::PoseStamped& goal,
                                        int num,
                                        bool is_start_point)
  {
    if (num >= 49)
      return;
    tf2::Transform minimap2path, world2path;
    world2path.setOrigin(tf2::Vector3(goal.pose.position.x, goal.pose.position.y, 0.0)); //设置原点偏移量
    world2path.setRotation(tf2::Quaternion(0, 0, 0, 1)); //设置原点偏移量
    minimap2path = minimap2world_ * world2path; //这里其实是变换矩阵相乘
    if (is_start_point)
    {
      map_sentry_data->start_position_x = minimap2path.getOrigin().x() * 10.0; //乘10是更改精度单位，米改成分米
      map_sentry_data->start_position_y = minimap2path.getOrigin().y() * 10.0;
    }
    else
    {
      map_sentry_data->delta_x[num] = (int8_t)(minimap2path.getOrigin().x() * 10.0 - last_point_x_ * 10.0);
      map_sentry_data->delta_y[num] = (int8_t)(minimap2path.getOrigin().y() * 10.0 - last_point_y_ * 10.0);
    }
    last_point_x_ = minimap2path.getOrigin().x();
    last_point_y_ = minimap2path.getOrigin().y();
  }

  void MiniMapTools::targetPoseTransform(float sub_x, float sub_y, geometry_msgs::PoseStamped* target_pose)
  {
    tf2::Transform target2minimap, target2world;
    target2minimap.setOrigin(tf2::Vector3(sub_x, sub_y, 0));
    target2minimap.setRotation(tf2::Quaternion(0, 0, 0, 1));
    target2world = target2minimap * minimap2world_;
    target_pose->header.frame_id = "map";
    target_pose->pose.position.x = target2world.getOrigin().x();
    target_pose->pose.position.y = target2world.getOrigin().y();
    target_pose->pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));
  }

  [[nodiscard]] geometry_msgs::PoseStamped MiniMapTools::getConductPoint()
  {
    geometry_msgs::PoseStamped target_pose;

    targetPoseTransform(
      subscriber_.msgGetter<rm_msgs::ClientMapSendData>(perception::Subscriber::TopicId::CLIENT_MAP_SEND_DATA).message.
                  target_position_x,
      subscriber_.msgGetter<rm_msgs::ClientMapSendData>(perception::Subscriber::TopicId::CLIENT_MAP_SEND_DATA).message.
                  target_position_y, &target_pose);
    publisher_.getPublishers()->conduct_point_pub_.publish(target_pose);
    return target_pose;
  }

  NavigationTools::NavigationTools(BT::Blackboard& blackboard, perception::Subscriber& subscriber,
                                   perception::TfAccessor& tf_viewer, CmdTools& cmd_tools, PlannerTools& planner_tools,
                                   GimbalTools& gimbal_tools, ros::NodeHandle& bt_nh) : blackboard_(blackboard),
    subscriber_(subscriber), tf_accessor_(tf_viewer), cmd_tools_(cmd_tools), planner_tools_(planner_tools),
    gimbal_tools_(gimbal_tools)
  {
    mbf_client_ = std::make_unique<actionlib::SimpleActionClient<mbf_msgs::MoveBaseAction>>(
      "/move_base_flex/move_base", true);
    chassis_align_pid_ = control_toolbox::Pid(6, 0, 0.2, 0, 0);
    last_align_time_ = ros::Time(0);
    segment_crosses_obstacle_client_ = bt_nh.serviceClient<dx_map_server::SegmentCrossesObstacle>(
      "/dx_map_server/segment_crosses_obstacle");
    set_minco_time_weight_client_ = bt_nh.serviceClient<rm_msgs::SetMincoLimits>("/move_base_flex/DxGlobalPlanner/set_minco_limits");
    if (!blackboard_.get<double>("max_planning_period", max_planning_period_))
    {
      ROS_ERROR("BT can not access key name [max_planning_period] in NavigationTools , default value is 30.0");
      max_planning_period_ = 30.0;
    }
    if (!blackboard_.get<std::unordered_map<std::string, std::vector<geometry_msgs::PoseStamped>>>(
      "all_zones", all_zones))
    {
      ROS_ERROR("BT can not access key name [all_zones] , no default param");
    }
    if (!blackboard_.get<std::unordered_map<std::string, std::vector<geometry_msgs::PointStamped>>>(
      "pos_detection_polygons", pos_detection_polygons))
    {
      ROS_ERROR("BT can not access key name [pos_detection_polygons] , no default param");
    }
    if (!blackboard_.get<double>("chase_freq", chase_freq_))
    {
      ROS_ERROR("BT can not access key name [chase_freq] in NavigationTools , default value is 15.0");
      chase_freq_ = 15.0;
    }
    if (!blackboard.get<double>("chase_distance", chase_distance_))
    {
      ROS_ERROR("BT can not access key name [chase_distance] in NavigationTools , default value is 2.0");
    }
    if (!blackboard.get<double>("chase_tolerance", chase_tolerance_))
    {
      ROS_ERROR("BT can not access key name [chase_tolerance] in NavigationTools , default value is 0.5");
    }
    if (!blackboard_.get<std::unordered_map<std::string, std::pair<geometry_msgs::Point, geometry_msgs::Point>>>(
      "hole_lines", hole_half_points_))
    {
      ROS_ERROR("BT can not access key name [hole_lines] in NavigationTools , no default param");
    }
    if (!blackboard_.get<std::unordered_map<std::string, types::HoleDoorLines>>(
      "hole_door_lines", hole_door_lines_))
    {
      ROS_ERROR("BT can not access key name [hole_door_lines] in NavigationTools , no default param");
    }
    if (!blackboard_.get<std::unordered_map<std::string, double>>("hole_line_yaws", hole_line_yaws_))
    {
      ROS_ERROR("BT can not access key name [hole_line_yaws] in NavigationTools , no default param");
    }
    blackboard_.get<double>("road_area_align_yaw_tolerance", road_area_align_yaw_tolerance_);
    blackboard_.get<double>("road_area_align_angular_vel", road_area_align_angular_vel_);
    blackboard_.get<double>("road_area_align_timeout", road_area_align_timeout_);
    XmlRpc::XmlRpcValue standby_velocity_cfg;
    if (blackboard_.get<XmlRpc::XmlRpcValue>("standby_velocity", standby_velocity_cfg) &&
      standby_velocity_cfg.getType() == XmlRpc::XmlRpcValue::TypeArray &&
      standby_velocity_cfg.size() >= 3)
    {
      slow_gyro_velocity_ = {
        static_cast<double>(standby_velocity_cfg[0]),
        static_cast<double>(standby_velocity_cfg[1]),
        static_cast<double>(standby_velocity_cfg[2])
      };
    }
    else
    {
      ROS_ERROR("BT can not access key name [standby_velocity] in NavigationTools , keep default [1.4, 3.0, 1.7]");
    }
    if (!blackboard_.get<double>("move_gyro_speed", move_gyro_speed_))
    {
      ROS_ERROR("BT can not access key name [move_gyro_speed] in NavigationTools , default value is 1.0");
      move_gyro_speed_ = 1.0;
    }
  }

  void NavigationTools::reachGoalJudgement(const actionlib::SimpleClientGoalState& state,
                                           const mbf_msgs::MoveBaseResultConstPtr& result)
  {
    if (state.state_ != actionlib::SimpleClientGoalState::SUCCEEDED || !result ||
      result->outcome != mbf_msgs::MoveBaseResult::SUCCESS)
    {
      ROS_INFO_THROTTLE(0.5, "failed to reach goal");
      patrol_state_ = PatrolState::IDLE;
      has_determined_goal_ = false; //目标失败，解锁取下一个
      return;
    }
    patrol_state_ = PatrolState::REACHED;
    reach_time_ = ros::Time::now();
  }

  void NavigationTools::patrol(const geometry_msgs::PoseStamped& point, double residence_time_at_point,
                               bool is_conduct_mode, bool move_need_gyro, bool reached_need_gyro)
  {
    if (isHoleMissionLocked())
      move_need_gyro = false;
    cmd_tools_.getSenders()->chassis_command_sender_->setMode(rm_msgs::ChassisCmd::RAW);
    cmd_tools_.getSenders()->chassis_command_sender_->getMsg()->command_source_frame = "base_link";
    ros::Time time = ros::Time::now();
    if (checkMbfClientState())
    {
      if (patrol_state_ == PatrolState::IDLE || patrol_state_ == PatrolState::TIMEOUT)
      {
        int sentry_intention = is_conduct_mode
                                 ? static_cast<int>(types::SentryIntention::MoveToTheTargetPoint)
                                 : static_cast<int>(types::SentryIntention::DefendAtTheTargetPoint);
        blackboard_.set<int>("sentry_intention", sentry_intention); //设置sentry intention，给minimap tool使用
        mbf_client_->cancelGoal();
        mbf_goal_.target_pose = point;
        mbf_goal_.direct_track = false;
        mbf_client_->sendGoal(mbf_goal_, [this](const actionlib::SimpleClientGoalState& state,
                                                const mbf_msgs::MoveBaseResultConstPtr& result)
        {
          reachGoalJudgement(state, result);
        });
        if (move_need_gyro == true)
        {
          planner_tools_.setGyroSpeed(move_gyro_speed_);
        }
        else
        {
          planner_tools_.setGyroSpeed(0.0);
        }
        patrol_state_ = PatrolState::MOVING;
        ROS_INFO_STREAM_THROTTLE(0.5, "Present target point is: " << mbf_goal_.target_pose.pose.position.x << ","
                                 << mbf_goal_.target_pose.pose.position.y
                                 << ",patrol sequential index:" << patrol_sequential_index_);
        planning_start_time_ = ros::Time::now();
      }
      else
      {
        if (patrol_state_ == PatrolState::REACHED) //目标点信息发出去且到达目标，但是没有待够时间以重设has_determined_goal标志位的情况
        {
          cmd_tools_.getSenders()->chassis_command_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
          if (reached_need_gyro == true)
          {
            const double gyro_t = (ros::Time::now() - reach_time_).toSec();
            const double vel_scale = -slow_gyro_velocity_[0] *
              std::pow(std::abs(std::sin(2.0 * M_PI * gyro_t / slow_gyro_velocity_[1])), 5) + slow_gyro_velocity_[2];
            cmd_tools_.getSenders()->vel_2d_command_sender_->setAngularZVel(vel_scale);
            cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
          }
          else
          {
            cmd_tools_.getSenders()->vel_2d_command_sender_->setAngularZVel(0.0);
            cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
          }
          if (ros::Time::now() - reach_time_ > ros::Duration(residence_time_at_point))
          {
            patrol_state_ = PatrolState::IDLE;
            has_determined_goal_ = false; //停留够久，解锁取下一个点
            ROS_INFO_THROTTLE(0.5, "Stay there long enough, change goal.");
          }
        }
        else //目标点信息发出去但是还没有到达目标的情况，可能出现一些状况导致无法到达，因此需要做超时检测
        {
          cmd_tools_.getSenders()->chassis_command_sender_->power_limit_->updateState(rm_common::PowerLimit::BURST);
          if (ros::Time::now() - planning_start_time_ > ros::Duration(max_planning_period_))
          {
            mbf_client_->cancelGoal();
            patrol_state_ = PatrolState::TIMEOUT;
            has_determined_goal_ = false; //规划超时，解锁取下一个点
            ROS_INFO_THROTTLE(0.5, "Planning timeout, change goal.");
          }
        }
      }
    }
    if (reached_need_gyro == true && patrol_state_ == PatrolState::REACHED)
    {
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true, false);
    }
    else if (move_need_gyro == true && patrol_state_ == PatrolState::MOVING)
    {
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true, true);
    }
    else
    {
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, false, false);
    }
  }

  geometry_msgs::PoseStamped NavigationTools::getPatrolPoint(const std::string& patrol_area_name,
                                                             const bool sequential_patrol_enable)
  {
    std::vector<geometry_msgs::PoseStamped> points = all_zones[patrol_area_name];
    if (points.empty())
    {
      ROS_ERROR_THROTTLE(0.5, "Patrol area has no points: %s", patrol_area_name.c_str());
      geometry_msgs::PoseStamped fallback;
      fallback.header.frame_id = "map";
      return fallback;
    }
    if (sequential_patrol_enable) //顺序取点
    {
      if (!has_determined_goal_) //取到目标后锁定，防止每 tick 重复累加导致跳点/重复点
      {
        if (last_patrol_area_name_ != patrol_area_name)
          patrol_sequential_index_ = -1;
        patrol_sequential_index_ = ((patrol_sequential_index_ + 1) % points.size());
        has_determined_goal_ = true;
      }
      last_patrol_area_name_ = patrol_area_name;
      return points[patrol_sequential_index_];
    }
    else //随机取点
    {
      unsigned int rand_index = (rand() % points.size());
      last_patrol_area_name_ = patrol_area_name;
      return points[rand_index];
    }
  }

  actionlib::SimpleActionClient<mbf_msgs::MoveBaseAction>* NavigationTools::getMbfClient() const
  {
    return mbf_client_.get();
  }

  double NavigationTools::getMoveGyroSpeed() const
  {
    return move_gyro_speed_;
  }

  bool NavigationTools::checkMbfClientState()
  {
    bool is_server_connect = getMbfClient()->waitForServer(ros::Duration(0.1));
    if (!is_server_connect)
    {
      ROS_WARN_THROTTLE(0.5, "action not connect");
      if (last_action_state_)
      {
        last_mbf_retry_time_ = ros::Time::now();
        resetMbfClient();
      }
      else if (ros::Time::now() - last_mbf_retry_time_ > ros::Duration(2.0))
      {
        resetMbfClient();
        last_mbf_retry_time_ = ros::Time::now();
      }
    }
    last_action_state_ = is_server_connect;
    return is_server_connect;
  }

  void NavigationTools::resetMbfClient()
  {
    if (!mbf_client_)
    {
      return;
    }
    mbf_client_->cancelAllGoals();
    patrol_state_ = PatrolState::IDLE;
    has_determined_goal_ = false;
    last_action_state_ = false;
  }

  void NavigationTools::releasePatrolState()
  {
    patrol_state_ = PatrolState::IDLE;
  }

  bool NavigationTools::isHoleMissionLocked() const
  {
    const auto state = hole_mission_.state;
    return state == HoleCrossState::ALIGN || state == HoleCrossState::ZIP ||
      state == HoleCrossState::GO_POST || state == HoleCrossState::UNZIP;
  }

  void NavigationTools::resetPatrolState()
  {
    patrol_state_ = PatrolState::IDLE;

    if (isHoleMissionLocked())
    {
      //过洞任务已过第一个点，保留状态等任务节点恢复后继续
      const ros::Time now = ros::Time::now();
      hole_mission_.goal_sent = false;
      hole_mission_.state_enter_time = now; //恢复后重新计当前状态的保持时间
      if (hole_mission_.state == HoleCrossState::ALIGN)
      {
        hole_mission_.align_start_time = now;
        hole_mission_.align_settle_start_time = ros::Time(0);
      }
      planner_tools_.setYawHold(false);
      return;
    }

    planner_tools_.setYawHold(false);
    has_determined_goal_ = false;
    if (hole_mission_.state != HoleCrossState::IDLE)
    {
      rm_msgs::SetMincoLimits set_minco_time_weight;
      set_minco_time_weight.request.use_yaml = true;
      set_minco_time_weight_client_.call(set_minco_time_weight);
    }
    hole_mission_ = HoleMission{};
    blackboard_.set<bool>("is_mission_lock_gimbal", false);
  }

  void NavigationTools::abortHoleMission()
  {
    if (hole_mission_.state != HoleCrossState::IDLE)
    {
      rm_msgs::SetMincoLimits set_minco_time_weight;
      set_minco_time_weight.request.use_yaml = true;
      set_minco_time_weight_client_.call(set_minco_time_weight);
      applyRollZipped(false);
    }
    planner_tools_.setYawHold(false);
    if (mbf_client_)
    {
      mbf_client_->cancelGoal();
    }
    patrol_state_ = PatrolState::IDLE;
    has_determined_goal_ = false;
    hole_mission_ = HoleMission{};
    blackboard_.set<bool>("is_mission_lock_gimbal", false);
  }

  bool NavigationTools::stepHoleCrossing()
  {
    if (hole_mission_.state == HoleCrossState::IDLE && !enterHoleMission()) //判定是否进入过洞任务
    {
      blackboard_.set<bool>("is_mission_lock_gimbal", false);
      return false;
    }
    holeMissionStep();
    blackboard_.set<bool>("is_mission_lock_gimbal", isHoleMissionLocked());
    return true;
  }

  bool NavigationTools::enterHoleMission()
  {
    const auto path = subscriber_.msgGetter<nav_msgs::Path>(perception::Subscriber::TopicId::PLAN);
    if (ros::Time::now() - path.stamp > ros::Duration(0.3))
    {
      return false;
    }
    if (path.message.poses.size() <= 2)
    {
      ROS_WARN_THROTTLE(0.5, "stepHoleCrossing path is too small !!! size <= 2");
      return false;
    }

    std::vector<geometry_msgs::Point> path_points;
    path_points.reserve(path.message.poses.size());
    for (const auto& pose : path.message.poses)
    {
      geometry_msgs::Point point;
      point.x = pose.pose.position.x;
      point.y = pose.pose.position.y;
      point.z = pose.pose.position.z;
      path_points.push_back(point);
    }

    std::string robot_color;
    if (!blackboard_.get<std::string>("robot_color", robot_color))
    {
      ROS_ERROR("[hole] stepHoleCrossing can not read [robot_color]");
      return false;
    }

    std::string hole_name; //洞口名称
    bool is_forward{false}; //前向过洞还是反向过洞
    if (!determineHoleToCross(path_points, robot_color, hole_name, is_forward))
    {
      return false;
    }

    const auto half_points = hole_half_points_.find(hole_name);
    if (half_points == hole_half_points_.end())
    {
      return false;
    }

    const bool own_is_blue = (robot_color == "blue");
    const geometry_msgs::Point own_side_point = own_is_blue ? half_points->second.second : half_points->second.first;
    const geometry_msgs::Point enemy_side_point = own_is_blue ? half_points->second.first : half_points->second.second;

    hole_mission_.hole_name = hole_name;
    hole_mission_.is_forward = is_forward;
    hole_mission_.pre_point.header.frame_id = "map";
    hole_mission_.post_point.header.frame_id = "map";
    hole_mission_.pre_point.pose.position = is_forward ? own_side_point : enemy_side_point;
    hole_mission_.post_point.pose.position = is_forward ? enemy_side_point : own_side_point;

    const double pre_x = hole_mission_.pre_point.pose.position.x;
    const double pre_y = hole_mission_.pre_point.pose.position.y;
    const double post_x = hole_mission_.post_point.pose.position.x;
    const double post_y = hole_mission_.post_point.pose.position.y;
    hole_mission_.target_yaw = std::atan2(post_y - pre_y, post_x - pre_x);

    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, hole_mission_.target_yaw);
    hole_mission_.pre_point.pose.orientation = tf2::toMsg(quaternion);
    hole_mission_.post_point.pose.orientation = hole_mission_.pre_point.pose.orientation;

    hole_mission_.goal_sent = false;
    hole_mission_.state = HoleCrossState::GO_PRE;
    hole_mission_.state_enter_time = ros::Time::now();
    ROS_INFO("[hole] enter hole=%s forward=%d pre=(%.3f,%.3f) post=(%.3f,%.3f) yaw=%.3f", hole_name.c_str(),
             static_cast<int>(is_forward), pre_x, pre_y, post_x, post_y, hole_mission_.target_yaw);
    return true;
  }

  void NavigationTools::holeMissionStep()
  {
    const ros::Time now = ros::Time::now();
    const double elapsed = (now - hole_mission_.state_enter_time).toSec();

    switch (hole_mission_.state)
    {
    case HoleCrossState::GO_PRE:
    case HoleCrossState::GO_POST:
      {
        const geometry_msgs::PoseStamped& goal = (hole_mission_.state == HoleCrossState::GO_PRE)
                                                   ? hole_mission_.pre_point
                                                   : hole_mission_.post_point;
        if (!hole_mission_.goal_sent)
        {
          releasePatrolState();
          hole_mission_.goal_sent = true;
          if (hole_mission_.state == HoleCrossState::GO_POST)
          {
            planner_tools_.setYawHold(true, hole_mission_.target_yaw); //恢复被暂停的穿洞段航向锁
          }
        }
        if (hole_mission_.state == HoleCrossState::GO_POST)
        {
          applyRollZipped(true); //到达判定前先保持折叠，避免到达那一 tick 被展开
        }
        if (holeGoalReached(goal))
        {
          if (hole_mission_.state == HoleCrossState::GO_PRE)
          {
            bool is_track_lock_gimbal = false;
            blackboard_.get<bool>("is_track_lock_gimbal",is_track_lock_gimbal);
            if (is_track_lock_gimbal == true)
            {
              patrol(goal,5,false,true,true);
              break;
            }

            hole_mission_.state = HoleCrossState::ALIGN;
            hole_mission_.align_start_time = now;
            hole_mission_.align_settle_start_time = ros::Time(0);
            last_align_time_ = ros::Time(0);
            chassis_align_pid_.reset();
            getMbfClient()->cancelGoal();
          }
          else
          {
            hole_mission_.state = HoleCrossState::UNZIP;
            planner_tools_.setYawHold(false); //穿洞段结束，解除航向锁定
            rm_msgs::SetMincoLimits set_minco_time_weight;
            set_minco_time_weight.request.use_yaml = true;
            set_minco_time_weight_client_.call(set_minco_time_weight);
          }
          hole_mission_.state_enter_time = now;
          break;
        }
        if (patrol_state_ == PatrolState::TIMEOUT)
        {
          ROS_WARN("[hole] patrol timeout, abort mission");
          getMbfClient()->cancelGoal();
          planner_tools_.setYawHold(false);
          applyRollZipped(false);
          rm_msgs::SetMincoLimits set_minco_time_weight;
          set_minco_time_weight.request.use_yaml = true;
          set_minco_time_weight_client_.call(set_minco_time_weight);
          releasePatrolState();
          hole_mission_ = HoleMission{};
          break;
        }
        if (hole_mission_.state != HoleCrossState::GO_POST)
        {
          bool track_lock = false;
          blackboard_.get<bool>("is_track_lock_gimbal", track_lock);
          if (!track_lock)
            gimbal_tools_.yawSlowRoundStep(); //去第一个点途中保持云台旋转扫描
        }
        patrol(goal, 0.1, false, hole_mission_.state == HoleCrossState::GO_PRE, false);
        break;
      }

    case HoleCrossState::ALIGN:
      {
        mbf_client_->cancelGoal();
        double current_yaw = 0.0;
        double odom_yaw_in_map = 0.0;
        double gimbal_yaw = 0.0;
        double gimbal_pitch = 0.0;
        try
        {
          current_yaw = yawFromQuat(tf_accessor_.getTfTransform(
            perception::TfAccessor::FrameId::MAP,
            perception::TfAccessor::FrameId::BASE_LINK).transform.rotation);
          odom_yaw_in_map = yawFromQuat(tf_accessor_.getTfTransform(
            perception::TfAccessor::FrameId::MAP,
            perception::TfAccessor::FrameId::ODOM).transform.rotation);
          gimbal_yaw = yawFromQuat(tf_accessor_.getTfTransform(
            perception::TfAccessor::FrameId::ODOM,
            perception::TfAccessor::FrameId::YAW).transform.rotation);
          double roll = 0.0, yaw = 0.0;
          quatToRPY(tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::ODOM,
                                                perception::TfAccessor::FrameId::PITCH).transform.rotation,
                    roll, gimbal_pitch, yaw);
        }
        catch (const tf2::TransformException& ex)
        {
          ROS_WARN_THROTTLE(0.5, "[hole] align can not get pose: %s", ex.what());
          last_align_time_ = ros::Time(0);
          break;
        }

        const double gimbal_target_yaw = hole_mission_.target_yaw - odom_yaw_in_map;
        cmd_tools_.sendGimbalTrajTo(gimbal_target_yaw, gimbal_pitch);

        const double yaw_error = angles::shortest_angular_distance(current_yaw, hole_mission_.target_yaw);
        const double gimbal_yaw_error = angles::shortest_angular_distance(gimbal_yaw, gimbal_target_yaw);

        if (std::fabs(yaw_error) <= road_area_align_yaw_tolerance_ &&
          std::fabs(gimbal_yaw_error) <= road_area_align_yaw_tolerance_)
        {
          last_align_time_ = ros::Time(0);
          if (hole_mission_.align_settle_start_time.isZero())
          {
            hole_mission_.align_settle_start_time = now;
          }
          cmd_tools_.getSenders()->vel_2d_command_sender_->setZero(); //底盘到达指定角度的时候停止输出
          cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(now, true);
          cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(now);
          if ((now - hole_mission_.align_settle_start_time).toSec() > kHoleAlignSettleDuration)
          {
            ROS_INFO("[hole] align settled yaw_err=%.3f gimbal_err=%.3f", yaw_error, gimbal_yaw_error);
            hole_mission_.state = HoleCrossState::ZIP;
            hole_mission_.state_enter_time = now;
            rm_msgs::SetMincoLimits set_minco_time_weight;
            set_minco_time_weight.request.time_weight = 8000.0;
            set_minco_time_weight.request.use_yaml = false;
            set_minco_time_weight_client_.call(set_minco_time_weight);
          }
          break;
        }
        hole_mission_.align_settle_start_time = ros::Time(0); //又超出容差，重新计稳定时间

        if ((now - hole_mission_.align_start_time).toSec() > road_area_align_timeout_)
        {
          ROS_WARN("[hole] align timeout err=%.3f gimbal_err=%.3f, abort mission", yaw_error, gimbal_yaw_error);
          cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
          cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(now, true);
          cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(now);
          applyRollZipped(false);
          rm_msgs::SetMincoLimits set_minco_time_weight;
          set_minco_time_weight.request.use_yaml = true;
          set_minco_time_weight_client_.call(set_minco_time_weight);
          releasePatrolState();
          hole_mission_ = HoleMission{};
          break;
        }

        mbf_client_->cancelGoal();
        double angular_z = 0.0;
        if (last_align_time_.isZero())
        {
          angular_z = std::fabs(road_area_align_angular_vel_);
          last_align_time_ = now;
        }
        else
        {
          angular_z = chassis_align_pid_.computeCommand(yaw_error, now - last_align_time_);
          last_align_time_ = now;
        }

        cmd_tools_.getSenders()->vel_2d_command_sender_->set2DVelAngularVelocity(
          0.0, 0.0, std::copysign(angular_z, yaw_error));
        cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(now, true);
        cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(now);
        ROS_INFO_THROTTLE(0.5, "[hole] aligning target=%.3f current=%.3f err=%.3f gimbal_err=%.3f",
                          hole_mission_.target_yaw, current_yaw, yaw_error, gimbal_yaw_error);
        break;
      }

    case HoleCrossState::ZIP:
      {
        applyRollZipped(true);
        if (elapsed > kHoleZippedDuration) //折叠命令发够时间的情况
        {
          hole_mission_.state = HoleCrossState::GO_POST;
          hole_mission_.goal_sent = false;
          hole_mission_.state_enter_time = now;
          planner_tools_.setYawHold(true, hole_mission_.target_yaw); //穿洞段锁航向，同时把规划器的小陀螺转速清零
        }
        break;
      }

    case HoleCrossState::UNZIP:
      {
        applyRollZipped(false);
        if (elapsed > 0.05)
        {
          ROS_INFO("[hole] mission done");
          releasePatrolState();
          hole_mission_ = HoleMission{};
        }
        break;
      }

    case HoleCrossState::IDLE:
    default:
      break;
    }
  }

  bool NavigationTools::holeGoalReached(const geometry_msgs::PoseStamped& goal)
  {
    double pre_hole_reach_tolerance = 0.1;
    double post_hole_reach_tolerance = 0.6;
    if (patrol_state_ == PatrolState::REACHED)
    {
      return true;
    }
    if (patrol_state_ == PatrolState::MOVING && mbf_client_ &&
      mbf_client_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
      return true;
    }
    try
    {
      const auto cur_in_map = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,
                                                          perception::TfAccessor::FrameId::BASE_LINK);
      return std::hypot(cur_in_map.transform.translation.x - goal.pose.position.x,
                        cur_in_map.transform.translation.y - goal.pose.position.y) < (hole_mission_.state ==
             HoleCrossState::GO_PRE
               ? pre_hole_reach_tolerance
               : post_hole_reach_tolerance);
    }
    catch (const tf2::TransformException&)
    {
      return false;
    }
  }

  void NavigationTools::applyRollZipped(bool zipped)
  {
    if (zipped == false)
    {
      if (cmd_tools_.getIsZipped() == true)
      {
        cmd_tools_.setRollUnzipped();
      }
      else
      {
        cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
        cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
      }
    }
    else
    {
      cmd_tools_.setRollZipped();
    }
  }

  bool NavigationTools::isPointInPolygon(const geometry_msgs::Point& point,
                                         const std::vector<geometry_msgs::PointStamped>& polygon)
  {
    int n = polygon.size();
    int count = 0;
    for (int i = 0; i < n; ++i)
    {
      if (point.x == polygon[i].point.x && point.y == polygon[i].point.y)
        return true;
      if (point.x == polygon[(i + 1) % n].point.x &&
        point.y == polygon[(i + 1) % n].point.y)
        return true;

      if ((point.y < polygon[i].point.y) !=
        (point.y < polygon[(i + 1) % n].point.y))
      {
        double x = (polygon[(i + 1) % n].point.x - polygon[i].point.x) *
          (point.y - polygon[i].point.y) /
          (polygon[(i + 1) % n].point.y - polygon[i].point.y) +
          polygon[i].point.x;
        if (x > point.x)
          count++;
        else if (x == point.x)
          return true;
      }
    }
    return count % 2 == 1;
  }

  [[nodiscard]] std::unordered_set<std::string> NavigationTools::determinePolygonsInWhich(
    const geometry_msgs::Point& point)
  {
    std::unordered_set<std::string> polygons_in_which;
    for (const auto& pair : pos_detection_polygons)
    {
      if (isPointInPolygon(point, pair.second))
        polygons_in_which.insert(pair.first);
    }
    return polygons_in_which;
  }

  bool NavigationTools::chase(bool restricted)
  {
    ros::Time time = ros::Time::now();
    if (time - last_chase_time_ <= ros::Duration(1.0 / chase_freq_))
      return true;

    last_chase_time_ = time;
    geometry_msgs::PointStamped target_at_map;
    try
    {
      track_point_.point = subscriber_.msgGetter<rm_msgs::TrackData>(
        perception::Subscriber::TopicId::TRACK_DATA).message.position;
      geometry_msgs::TransformStamped transform_stamped =
        tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP, perception::TfAccessor::FrameId::TRACK);
      tf2::doTransform(track_point_, target_at_map, transform_stamped);
    }
    catch (tf2::TransformException& ex)
    {
      ROS_ERROR_THROTTLE(0.5, "Failed to transform point: %s", ex.what());
      return false;
    }

    geometry_msgs::Point robot_at_map;
    try
    {
      geometry_msgs::TransformStamped robot_in_map =
        tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP, perception::TfAccessor::FrameId::BASE_LINK);
      robot_at_map.x = robot_in_map.transform.translation.x;
      robot_at_map.y = robot_in_map.transform.translation.y;
      robot_at_map.z = robot_in_map.transform.translation.z;
    }
    catch (tf2::TransformException& ex)
    {
      ROS_ERROR_THROTTLE(0.5, "Failed to transform robot pose: %s", ex.what());
      return false;
    }

    int boundary_ok = -1;
    geometry_msgs::Point chase_point;
    if (restricted)
    {
      boundary_ok = getRestrictedChasePoint(target_at_map.point, robot_at_map, chase_point) ? 1 : 0;
      if (boundary_ok == 0)
        chase_point = robot_at_map; // 目标仍在当前区域内：原地停住
    }
    else
    {
      chase_point = getChasePoint(target_at_map.point, robot_at_map);
    }

    const bool mode_changed = (restricted != last_restricted_);
    last_restricted_ = restricted;

    const double drift = has_chase_goal_
                           ? std::hypot(chase_point.x - last_chase_goal_.x, chase_point.y - last_chase_goal_.y)
                           : 0.0;
    const bool rechase = !has_chase_goal_ || mode_changed || drift > kChaseRechaseDistance;
    if (rechase)
    {
      releasePatrolState();
      last_chase_goal_ = chase_point;
      has_chase_goal_ = true;
      ROS_INFO(
        "[BT][chase] goal mode=%s boundary_ok=%d rechase=1 drift=%.2f target=(%.2f,%.2f) robot=(%.2f,%.2f) chase=(%.2f,%.2f)",
        restricted ? "RESTRICTED" : "ALLOW", boundary_ok, drift,
        target_at_map.point.x, target_at_map.point.y,
        robot_at_map.x, robot_at_map.y,
        last_chase_goal_.x, last_chase_goal_.y);
    }
    else
    {
      ROS_INFO_THROTTLE(1.0, "[BT][chase] goal mode=%s state=%d target=(%.2f,%.2f) robot=(%.2f,%.2f) chase=(%.2f,%.2f)",
                        restricted ? "RESTRICTED" : "ALLOW", static_cast<int>(patrol_state_),
                        target_at_map.point.x, target_at_map.point.y,
                        robot_at_map.x, robot_at_map.y,
                        last_chase_goal_.x, last_chase_goal_.y);
    }

    geometry_msgs::PoseStamped chase_goal;
    chase_goal.header.frame_id = "map";
    chase_goal.pose.position = last_chase_goal_;
    chase_goal.pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));
    patrol(chase_goal, kChaseResidenceSec, false, true, true);
    blackboard_.set<int>("sentry_intention", static_cast<int>(types::SentryIntention::AttackAtTheTargetPoint));
    return true;
  }

  void NavigationTools::resetChaseState()
  {
    has_chase_goal_ = false;
    last_restricted_ = false;
    releasePatrolState();
  }

  geometry_msgs::Point NavigationTools::getChasePoint(const geometry_msgs::Point& target_point,
                                                      const geometry_msgs::Point& robot_point)
  {
    double goal_x, goal_y;
    double robot_x = robot_point.x;
    double robot_y = robot_point.y;
    double target_x = target_point.x;
    double target_y = target_point.y;

    double theta = atan2(robot_y - target_y, robot_x - target_x);

    // use polar coordinates to choose the point on a circle with the goal as the center
    float i = 0.0;
    geometry_msgs::PoseStamped target_pose;
    target_pose.header.frame_id = "map";
    bool find_pose = false;
    for (double r = chase_distance_; r >= chase_distance_ - chase_tolerance_; r -= 0.1)
    {
      if (find_pose)
        break;
      while (std::abs(i) < M_PI / 1.3)
      {
        if (find_pose)
          break;
        goal_x = target_x + r * cos(theta + i);
        goal_y = target_y + r * sin(theta + i);

        if (!segmentCrossesObstacle(target_x, target_y, goal_x, goal_y))
        {
          target_pose.pose.position.x = goal_x;
          target_pose.pose.position.y = goal_y;
          target_pose.pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));
          find_pose = true;
          ROS_INFO_THROTTLE(1.0, "find pose.");
        }
        if (i > 0)
          i = -i;
        else if (i <= 0)
          i = -i + 0.1;
      }
    }
    if (!find_pose)
    {
      ROS_WARN_THROTTLE(0.5, "[BT] getChasePoint : no free chase point, fallback to target point");
      target_pose.pose.position = robot_point;
      target_pose.pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));
    }
    res_.move_point = target_pose;
    res_.is_block_on_line = segmentCrossesObstacle(target_x, target_y, robot_x, robot_y);
    return target_pose.pose.position;
  }

  bool NavigationTools::getRestrictedChasePoint(const geometry_msgs::Point& target_point,
                                                const geometry_msgs::Point& robot_point,
                                                geometry_msgs::Point& out_point,
                                                double margin)
  {
    const auto regions = determinePolygonsInWhich(robot_point);
    if (regions.empty())
    {
      out_point = robot_point;
      return true;
    }

    const double dx = target_point.x - robot_point.x;
    const double dy = target_point.y - robot_point.y;
    const double distance = std::hypot(dx, dy);
    if (distance < 1e-9)
      return false;

    bool found = false;
    bool has_degenerate = false;
    double best_t = 0.0;

    for (const auto& region_name : regions)
    {
      const auto region_it = pos_detection_polygons.find(region_name);
      if (region_it == pos_detection_polygons.end() || region_it->second.size() < 3)
        continue;

      const auto& polygon = region_it->second;
      if (isPointInPolygon(target_point, polygon))
        continue;

      bool region_hit = false;
      double region_best_t = 0.0;
      for (std::size_t i = 0; i < polygon.size(); ++i)
      {
        const auto& a = polygon[i].point;
        const auto& b = polygon[(i + 1) % polygon.size()].point;
        double t = 0.0;
        if (!segmentIntersectionParam(robot_point, target_point, a, b, t))
          continue;
        if (t <= 1e-6 || t > 1.0 + 1e-6)
          continue;
        if (!region_hit || t < region_best_t)
        {
          region_hit = true;
          region_best_t = t;
        }
      }

      if (region_hit)
      {
        if (!found || region_best_t < best_t)
        {
          found = true;
          best_t = region_best_t;
        }
      }
      else
      {
        has_degenerate = true;
      }
    }

    if (!found)
    {
      if (has_degenerate)
      {
        out_point = robot_point;
        return true;
      }
      return false;
    }

    out_point.x = robot_point.x + best_t * dx;
    out_point.y = robot_point.y + best_t * dy;
    out_point.z = 0.0;

    const double effective_margin = std::min(margin, 0.5 * best_t * distance);
    if (effective_margin > 0.0)
    {
      out_point.x -= effective_margin * dx / distance;
      out_point.y -= effective_margin * dy / distance;
    }
    return true;
  }

  bool NavigationTools::segmentCrossesObstacle(double x1, double y1, double x2, double y2)
  {
    dx_map_server::SegmentCrossesObstacle srv;
    srv.request.x1 = x1;
    srv.request.y1 = y1;
    srv.request.x2 = x2;
    srv.request.y2 = y2;
    if (!segment_crosses_obstacle_client_.call(srv))
    {
      ROS_WARN_THROTTLE(0.5, "dx_map_server segment_crosses_obstacle call failed");
      return true;
    }
    return srv.response.crosses_obstacle;
  }

  void NavigationTools::resetLastTargetAtMap()
  {
    last_target_at_map_.point.x = 0;
    last_target_at_map_.point.y = 0;
    last_target_at_map_.point.z = 0;
  }

  bool NavigationTools::segmentsCross(const geometry_msgs::Point& a1, const geometry_msgs::Point& a2,
                                      const geometry_msgs::Point& b1, const geometry_msgs::Point& b2)
  {
    // a 线段两端点相对 b 线段所在直线的有向叉积（只在 x-y 平面判定）
    const double d1 = (b2.x - b1.x) * (a1.y - b1.y) - (b2.y - b1.y) * (a1.x - b1.x);
    const double d2 = (b2.x - b1.x) * (a2.y - b1.y) - (b2.y - b1.y) * (a2.x - b1.x);
    // b 线段两端点相对 a 线段所在直线的有向叉积
    const double d3 = (a2.x - a1.x) * (b1.y - a1.y) - (a2.y - a1.y) * (b1.x - a1.x);
    const double d4 = (a2.x - a1.x) * (b2.y - a1.y) - (a2.y - a1.y) * (b2.x - a1.x);
    // 严格相交：任意一条线段的两个端点分居另一条线段两侧
    return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
      ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
  }

  bool NavigationTools::segmentIntersectionParam(const geometry_msgs::Point& robot,
                                                 const geometry_msgs::Point& target,
                                                 const geometry_msgs::Point& a,
                                                 const geometry_msgs::Point& b,
                                                 double& t_out)
  {
    const double dx = target.x - robot.x;
    const double dy = target.y - robot.y;
    const double ex = b.x - a.x;
    const double ey = b.y - a.y;
    const double den = dx * ey - dy * ex;
    if (std::abs(den) < 1e-9)
      return false;

    const double wx = a.x - robot.x;
    const double wy = a.y - robot.y;
    const double t = (wx * ey - wy * ex) / den;
    const double u = (wx * dy - wy * dx) / den;
    if (u < -1e-6 || u > 1.0 + 1e-6)
      return false;

    t_out = t;
    return true;
  }

  bool NavigationTools::detectIsPassingHole(const geometry_msgs::Point& point1, const geometry_msgs::Point& point2)
  {
    for (const auto& hole_door_line : hole_door_lines_)
    {
      for (const auto& line : {hole_door_line.second.red, hole_door_line.second.blue})
      {
        if (segmentsCross(point1, point2, line.first, line.second))
        {
          return true;
        }
      }
    }
    return false;
  }

  bool NavigationTools::determineHoleToCross(const std::vector<geometry_msgs::Point>& path,
                                             const std::string& robot_color,
                                             std::string& hole_name, bool& is_forward_hole)
  {
    if (path.size() < 2 || hole_door_lines_.empty())
    {
      return false;
    }

    for (size_t i = 1; i < path.size(); ++i)
    {
      const std::string* crossed_hole = nullptr;
      for (const auto& hole_door_line : hole_door_lines_)
      {
        bool crossed = false;
        for (const auto& line : {hole_door_line.second.red, hole_door_line.second.blue})
        {
          if (segmentsCross(path[i - 1], path[i], line.first, line.second))
          {
            crossed = true;
            break;
          }
        }
        if (!crossed)
        {
          continue;
        }
        // 同一段路径命中多个洞时取洞名字典序最小的，保证结果可复现
        if (crossed_hole == nullptr || hole_door_line.first < *crossed_hole)
        {
          crossed_hole = &hole_door_line.first;
        }
      }
      if (crossed_hole == nullptr)
      {
        continue;
      }

      const auto half_points = hole_half_points_.find(*crossed_hole);
      if (half_points == hole_half_points_.end())
      {
        return false;
      }
      const geometry_msgs::Point& half_point_red = half_points->second.first;
      const geometry_msgs::Point& half_point_blue = half_points->second.second;
      const double axis_x = half_point_blue.x - half_point_red.x;
      const double axis_y = half_point_blue.y - half_point_red.y;
      const auto along_axis = [&](const geometry_msgs::Point& point)
      {
        return axis_x * (point.x - half_point_red.x) + axis_y * (point.y - half_point_red.y);
      };

      const bool toward_blue = along_axis(path[i]) > along_axis(path[i - 1]);
      hole_name = *crossed_hole;
      is_forward_hole = (robot_color == "blue") ? !toward_blue : toward_blue;
      ROS_WARN_THROTTLE(0.5,
                        "[hole] i=%d/%d front=(%.3f,%.3f) back=(%.3f,%.3f) seg=(%.3f,%.3f)->(%.3f,%.3f) "
                        "aF=%.3f aB=%.3f aI0=%.3f aI1=%.3f color=%s forward=%d",
                        static_cast<int>(i), static_cast<int>(path.size()),
                        path.front().x, path.front().y, path.back().x, path.back().y,
                        path[i - 1].x, path[i - 1].y, path[i].x, path[i].y,
                        along_axis(path.front()), along_axis(path.back()),
                        along_axis(path[i - 1]), along_axis(path[i]),
                        robot_color.c_str(), static_cast<int>(is_forward_hole));
      return true;
    }
    return false;
  }

  ControllerTools::ControllerTools(ros::NodeHandle& bt_nh) : bt_nh_(bt_nh)
  {
    bt_nh_.getParam("shooter_calibration", shooter_calibration_config_);
    controller_manager_ = std::make_unique<rm_common::ControllerManager>(bt_nh_);
    shooter_calibration_queue_ = std::make_unique<rm_common::CalibrationQueue>(
      shooter_calibration_config_, bt_nh_, *controller_manager_);

    XmlRpc::XmlRpcValue controllers_list;
    bt_nh_.getParam("controllers_list", controllers_list);
    ROS_ASSERT(controllers_list.getType() == XmlRpc::XmlRpcValue::TypeStruct);
    if (!controllers_list.hasMember("main_controllers"))
    {
      ROS_ERROR("ROS can not access key name [main_controllers] in ControllerTools");
      return;
    }

    //----------------------main controllers-------------------

    XmlRpc::XmlRpcValue main_ctrls_xml = controllers_list["main_controllers"];
    ROS_ASSERT(main_ctrls_xml.getType() == XmlRpc::XmlRpcValue::TypeArray);
    for (int i = 0; i < main_ctrls_xml.size(); i++)
    {
      if (main_ctrls_xml[i].getType() == XmlRpc::XmlRpcValue::TypeString)
      {
        main_controllers_.push_back(static_cast<std::string>(main_ctrls_xml[i]));
      }
      else
      {
        ROS_ERROR("Element at index %d in main_controllers is not a string!", i);
      }
    }

    //--------------------state controllers------------------------

    if (!controllers_list.hasMember("state_controllers"))
    {
      ROS_ERROR("ROS can not access key name [state_controllers] in ControllerTools");
    }
    else
    {
      XmlRpc::XmlRpcValue state_ctrls_xml = controllers_list["state_controllers"];
      ROS_ASSERT(state_ctrls_xml.getType() == XmlRpc::XmlRpcValue::TypeArray);
      for (int i = 0; i < state_ctrls_xml.size(); ++i)
      {
        if (state_ctrls_xml[i].getType() == XmlRpc::XmlRpcValue::TypeString)
        {
          state_controllers_.push_back(static_cast<std::string>(state_ctrls_xml[i]));
        }
        else
        {
          ROS_ERROR("Element at index %d in state_controllers is not a string!", i);
        }
      }
    }

    //--------------------calibration controllers------------------------

    XmlRpc::XmlRpcValue calibration_ctrls_xml = controllers_list["calibration_controllers"];
    ROS_ASSERT(main_ctrls_xml.getType() == XmlRpc::XmlRpcValue::TypeArray);
    for (int i = 0; i < calibration_ctrls_xml.size(); ++i)
    {
      if (calibration_ctrls_xml[i].getType() == XmlRpc::XmlRpcValue::TypeString)
      {
        calibration_controllers_.push_back(static_cast<std::string>(calibration_ctrls_xml[i]));
      }
      else
      {
        ROS_ERROR("Element at index %d in calibration_controllers is not a string!", i);
      }
    }
  }

  [[nodiscard]] rm_common::ControllerManager* ControllerTools::getControllerManager() const
  {
    return controller_manager_.get();
  }

  void ControllerTools::calibrate()
  {
    shooter_calibration_queue_->reset();
  }

  void ControllerTools::stopCalibration()
  {
    if (!controller_manager_ || !shooter_calibration_queue_)
    {
      return;
    }
    // 终止队列当前校准状态（若在校准中 itr→end，后续 update 变 no-op）；stop() 本身不恢复 shooter，需显式兜底
    shooter_calibration_queue_->stop();
    controller_manager_->startMainControllers();
    controller_manager_->stopCalibrationControllers();
  }

  void ControllerTools::ControllerUpdate()
  {
    if (!controller_manager_)
    {
      return;
    }
    ros::Time time = ros::Time::now();
    // // gimbal_calibration - DISABLED: gimbal does not need calibration
    // // if (gimbal_calibration_)
    // //   gimbal_calibration_->update(time);
    if (shooter_calibration_queue_)
    {
      shooter_calibration_queue_->update(time);
    }
    controller_manager_->update();
  }

  void ControllerTools::startStateController()
  {
    for (const auto& controller : state_controllers_)
    {
      controller_manager_->startController(controller);
    }
  }

  void ControllerTools::stopStateController()
  {
    for (const auto& controller : state_controllers_)
    {
      controller_manager_->stopController(controller);
    }
  }

  void ControllerTools::startMainController()
  {
    for (const auto& controller : main_controllers_)
    {
      controller_manager_->startController(controller);
    }
  }

  void ControllerTools::stopMainController()
  {
    for (const auto& controller : main_controllers_)
    {
      controller_manager_->stopController(controller);
    }
  }

  void ControllerTools::stopCalibrationController()
  {
    for (const auto& controller : calibration_controllers_)
    {
      controller_manager_->stopController(controller);
    }
  }

  void ControllerTools::stopGimbalController()
  {
      controller_manager_->stopController("gimbal_controller");
  }

  void ControllerTools::startGimbalController()
  {
    controller_manager_->startController("gimbal_controller");
  }

  GimbalTools::GimbalTools(perception::TfAccessor& tf_accessor, CmdTools& cmd_tools, ros::NodeHandle& bt_nh) :
    tf_accessor_(tf_accessor), cmd_tools_(cmd_tools), bt_nh(bt_nh)
  {
    ros::NodeHandle pitch_nh = ros::NodeHandle(bt_nh, "pitch");
    if (!pitch_nh.getParam("max_pitch_angle", max_pitch_angle_))
    {
      ROS_ERROR("GimbalTools can not get param named [max_pitch_angle]");
    }
    if (!pitch_nh.getParam("min_pitch_angle", min_pitch_angle_))
    {
      ROS_ERROR("GimbalTools can not get param names [min_pitch_angle]");
    }
    ros::NodeHandle slow_round_nh = ros::NodeHandle(bt_nh, "gimbal_behavior/yaw_slow_round");
    if (!(slow_round_nh.getParam("yaw_vel", yaw_slow_round_yaw_vel_) &&
      slow_round_nh.getParam("scan_range_circles", yaw_slow_round_scan_range_circles_) &&
      slow_round_nh.getParam("pitch_inside_vel", yaw_slow_round_pitch_inside_vel_) &&
      slow_round_nh.getParam("pitch_outside_vel", yaw_slow_round_pitch_outside_vel_) &&
      slow_round_nh.getParam("pitch_min", yaw_slow_round_pitch_min_) &&
      slow_round_nh.getParam("pitch_max", yaw_slow_round_pitch_max_) &&
      slow_round_nh.getParam("breach_thresholds", yaw_slow_round_breach_thresholds_)))
    {
      ROS_ERROR("GimbalTools can not get params in [gimbal_behavior/yaw_slow_round]");
    }
  }

  void GimbalTools::yawSlowRoundStep()
  {
    const ros::Time now = ros::Time::now();
    if (now - yaw_slow_round_last_step_time_ > ros::Duration(kYawSlowRoundReentryGap))
    {
      resetTrajToCurrent();
    }
    yaw_slow_round_last_step_time_ = now;

    lidarTwist(yaw_slow_round_yaw_vel_, yaw_slow_round_scan_range_circles_);
    updatePitchStrafeDirect(yaw_slow_round_pitch_min_, yaw_slow_round_pitch_max_,
                            yaw_slow_round_pitch_outside_vel_, yaw_slow_round_pitch_inside_vel_,
                            yaw_slow_round_breach_thresholds_);
    setStackGimbalRate();
  }

  void GimbalTools::updatePitchStrafeDirect(double min_angel, double max_angle, double pitch_outside_vel,
                                            double pitch_inside_vel, double breach_threshold)
  {
    geometry_msgs::TransformStamped pitch2yaw;
    try
    {
      pitch2yaw = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::YAW,
                                              perception::TfAccessor::FrameId::PITCH);
    }
    catch (tf2::TransformException& ex)
    {
      ROS_WARN_THROTTLE(0.5, "%s", ex.what());
      return;
    }
    double roll_temp, pitch, yaw_temp;
    quatToRPY(pitch2yaw.transform.rotation, roll_temp, pitch, yaw_temp);

    ROS_INFO("--------pitch is: %lf----------",pitch);

    if (pitch >= max_angle)
    {
      pitch_direct_ = -pitch_inside_vel;
      ROS_INFO("--------pitch dir is : %lf----------",pitch_direct_);
      if (pitch - max_angle >= breach_threshold)
        pitch_direct_ = -pitch_outside_vel;
    }
    else if (pitch <= min_angel)
    {
      pitch_direct_ = pitch_inside_vel;
      ROS_INFO("--------pitch dir is : %lf----------",pitch_direct_);
      if (pitch - min_angel <= -breach_threshold)
        pitch_direct_ = pitch_outside_vel;
    }
    else // pitch 在区间内部:保持一个固定方向继续扫,直到碰到边界
    {
      pitch_direct_ = (pitch_direct_ >= 0) ? pitch_inside_vel : -pitch_inside_vel; // 方向取上一次,保速扫
      ROS_INFO("--------pitch dir is : %lf----------",pitch_direct_);
    }
  }

  void GimbalTools::setStackGimbalRate(double scale_yaw, double scale_pitch)
  {
    if (cmd_tools_.getIsZipped() == true)
    {
      cmd_tools_.setRollUnzipped();
      return;
    }
    cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
    cmd_tools_.getSenders()->gimbal_command_sender_->setRate(scale_yaw, scale_pitch);

    if (ros::Time::now() - last_update_time_ > ros::Duration(0.02))
    {
      traj_pitch_ = scale_pitch * 0.02 + traj_pitch_; //原pitch加上速度等于本次pitch
      traj_yaw_ = scale_yaw * 0.02 + traj_yaw_;
      last_update_time_ = ros::Time::now();
    }

    if (traj_pitch_ > max_pitch_angle_)
      traj_pitch_ = max_pitch_angle_;
    if (traj_pitch_ < min_pitch_angle_)
      traj_pitch_ = min_pitch_angle_; //做保护
    cmd_tools_.getSenders()->gimbal_command_sender_->setGimbalTrajFrameId("odom"); //odom to base_yaw
    cmd_tools_.getSenders()->gimbal_command_sender_->setGimbalTraj(traj_yaw_, traj_pitch_);
    cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
  }

  void GimbalTools::setStackGimbalRate()
  {
    if (cmd_tools_.getIsZipped() == true)
    {
      cmd_tools_.setRollUnzipped();
      return;
    }
    cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
    cmd_tools_.getSenders()->gimbal_command_sender_->setRate(yaw_direct_, pitch_direct_);

    if (ros::Time::now() - last_update_time_ > ros::Duration(0.02))
    {
      traj_pitch_ = pitch_direct_ * 0.02 + traj_pitch_; //原pitch加上速度等于本次pitch
      traj_yaw_ = yaw_direct_ * 0.02 + traj_yaw_;
      last_update_time_ = ros::Time::now();
    }

    if (traj_pitch_ > max_pitch_angle_)
      traj_pitch_ = max_pitch_angle_;
    if (traj_pitch_ < min_pitch_angle_)
      traj_pitch_ = min_pitch_angle_; //做保护
    cmd_tools_.getSenders()->gimbal_command_sender_->setGimbalTrajFrameId("odom"); //odom to base_yaw
    cmd_tools_.getSenders()->gimbal_command_sender_->setGimbalTraj(traj_yaw_, traj_pitch_);
    cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
  }

  void GimbalTools::resetTrajToCurrent()
  {
    try
    {
      traj_yaw_ = yawFromQuat(tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::ODOM,
                                                          perception::TfAccessor::FrameId::YAW).transform.rotation);
      double roll, pitch, yaw;
      quatToRPY(tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::ODOM,
                                            perception::TfAccessor::FrameId::PITCH).transform.rotation,
                roll, pitch, yaw);
      traj_pitch_ = pitch;
    }
    catch (tf2::TransformException& ex)
    {
      ROS_WARN_THROTTLE(0.5, "%s", ex.what()); // tf异常时保持原值不重置
      return;
    }
    yaw_direct_ = 0.0; //复位速度,避免残留速度直行为前馈
    pitch_direct_ = 0.0; //后续 updatePitchStrafeDirect 会以当前pitch为界重新定方向
    circle_count_ = 0; //圈数清零,从0圈正向起扫,避免残留圈数导致立刻反向
    lidar_twist_last_yaw_ = traj_yaw_; //以当前位置为圈数判别的起点
    last_update_time_ = ros::Time::now(); //跳过首帧积分,防一进来就先跳一小步
    if (traj_pitch_ > max_pitch_angle_)
      traj_pitch_ = max_pitch_angle_;
    if (traj_pitch_ < min_pitch_angle_)
      traj_pitch_ = min_pitch_angle_; //防止越界目标引发PID饱和
    ROS_INFO("Gimbal traj reset to current: yaw=%lf pitch=%lf", traj_yaw_, traj_pitch_);
  }

  void GimbalTools::lidarTwist(double yaw_vel, int scan_range_circles)
  {
    geometry_msgs::TransformStamped yaw2map;
    try
    {
      yaw2map = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP, perception::TfAccessor::FrameId::YAW);
    }
    catch (tf2::TransformException& ex)
    {
      ROS_WARN_THROTTLE(0.5, "%s", ex.what());
      return;
    }
    double yaw = yawFromQuat(yaw2map.transform.rotation);

    if (circle_count_ <= 0)
      yaw_direct_ = cmd_tools_.smoothlyYawOutput(yaw_vel); //实际上就是限制加速度
    if (circle_count_ > scan_range_circles) //通过圈数计数器，使得其能够在0圈到指定圈数中来回正反转
      yaw_direct_ = cmd_tools_.smoothlyYawOutput(-yaw_vel);

    if (yaw_direct_ == yaw_vel || yaw_direct_ == -yaw_vel)
    {
      if (yaw - lidar_twist_last_yaw_ > M_PI) //处理计数器
      {
        circle_count_--;
      }
      else if (yaw - lidar_twist_last_yaw_ < -M_PI)
      {
        circle_count_++;
      }
      lidar_twist_last_yaw_ = yaw;
    }
  }

  void GimbalTools::setGimbalDirectPoint(geometry_msgs::PointStamped point_of_map)
  {
    if (cmd_tools_.getIsZipped() == true)
    {
      cmd_tools_.setRollUnzipped();
      return;
    }
    geometry_msgs::PointStamped point_of_odom;
    geometry_msgs::TransformStamped map2odom;
    map2odom = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::ODOM, perception::TfAccessor::FrameId::MAP);
    tf2::doTransform(point_of_map, point_of_odom, map2odom); //中文语义：将map坐标系的物体转换到odom下
    cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::DIRECT);
    cmd_tools_.getSenders()->gimbal_command_sender_->setPoint(point_of_odom);
    cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
  }

  void GimbalTools::setStackGimbalTrack()
  {
    if (cmd_tools_.getIsZipped() == true)
    {
      cmd_tools_.setRollUnzipped();
      return;
    }
    cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
    // double bullet_speed = union_cmd_sender_->double_barrel_cmd_sender_->getSpeed();
    double bullet_speed = cmd_tools_.getSenders()->shooter_command_sender_->getSpeed();
    cmd_tools_.getSenders()->gimbal_command_sender_->setBulletSpeed(bullet_speed);
    cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
  }

  AutoAimTools::AutoAimTools(ros::NodeHandle& bt_nh, CmdTools& cmd_tools,
                             auto_aim::DxTrackSwitchCaller& dx_track_switch_caller)
    : dx_track_switch_caller_(dx_track_switch_caller), bt_nh_(bt_nh), cmd_tools_(cmd_tools)
  {
    ros::NodeHandle buff_switch_nh(bt_nh_, "buff_switch");
    ros::NodeHandle buff_type_switch_nh(bt_nh_, "buff_type_switch");
    ros::NodeHandle exposure_switch_nh(bt_nh_, "exposure_switch");
    ros::NodeHandle detection_left_switch_nh(bt_nh_, "detection_left_switch");
    ros::NodeHandle detection_right_switch_nh(bt_nh_, "detection_right_switch");
    switch_detection_left_srv_ =
      std::make_unique<rm_common::SwitchDetectionCaller>(detection_left_switch_nh, "/Processor_left/status_change");
    switch_detection_right_srv_ =
      std::make_unique<rm_common::SwitchDetectionCaller>(detection_right_switch_nh, "/Processor_right/status_change");
    switch_buff_srv_ = std::make_unique<rm_common::SwitchDetectionCaller>(buff_switch_nh, "/buff_status_switch");
    switch_buff_type_srv_ = std::make_unique<rm_common::SwitchDetectionCaller>(
      buff_type_switch_nh, "/forecast/status_switch");
    switch_exposure_srv_ = std::make_unique<rm_common::SwitchDetectionCaller>(
      exposure_switch_nh, "/hk_camera/exposure_status_switch");
  }

  rm_msgs::TrackData AutoAimTools::normalizeTrackData(const rm_msgs::TrackData& input, const bool legacy_dx_track_ids)
  {
    rm_msgs::TrackData output = input;
    if (!legacy_dx_track_ids)
      return output;

    if (output.outpost_id != 0)
    {
      output.id = kInternalOutpostId;
      output.outpost_id = kInternalOutpostId;
    }
    else if (output.id == kLegacyDxTrackSentryId)
    {
      output.id = kInternalSentryId;
    }
    return output;
  }

  uint8_t AutoAimTools::normalizeDetectionId(const uint8_t id, const bool legacy_dx_track_ids)
  {
    if (!legacy_dx_track_ids)
      return id;
    if (id == kLegacyDxTrackOutpostId)
      return kInternalOutpostId;
    if (id == kLegacyDxTrackSentryId)
      return kInternalSentryId;
    return id;
  }

  rm_msgs::TargetDetectionArray AutoAimTools::normalizeDetectionArray(const rm_msgs::TargetDetectionArray& input,
                                                                      const bool legacy_dx_track_ids)
  {
    rm_msgs::TargetDetectionArray output = input;
    for (auto& detection : output.detections)
      detection.id = normalizeDetectionId(detection.id, legacy_dx_track_ids);
    return output;
  }
}

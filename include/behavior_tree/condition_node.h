//
// Created by root on 2026/3/19.
//

#ifndef NEW_BEHAVIOR_TREE_CONDITION_NODE_H
#define NEW_BEHAVIOR_TREE_CONDITION_NODE_H

#include <behaviortree_cpp/condition_node.h>
#include <fstream>
#include "common/types.h"

#include "behaviortree_cpp/action_node.h"
#include "common/tools.h"
#include "common/invincible_detection.h"
#include "common/chase_policy.h"
#include "common/aim_buff_flow.h"
#include <rm_msgs/BackData.h>

namespace condition_node
{
  class IsRefereeOnline : public BT::ConditionNode
  {
  public:
    IsRefereeOnline(const std::string& name, const BT::NodeConfig& config,
                    perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    BT::NodeStatus tick() override
    {
      ros::Time heat_data_stamp = subscriber_.msgGetter<rm_msgs::PowerHeatData>(perception::Subscriber::TopicId::POWER_HEAT_DATA).stamp;

      bool is_online = ros::Time::now() - heat_data_stamp < ros::Duration(0.3); //时间差小于0.3的时候视为referee online
      BT::NodeStatus status = is_online == true ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      return status;
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsGameInBattle : public BT::ConditionNode
  {
  public:
    IsGameInBattle(const std::string& name, const BT::NodeConfig& config,
                   perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    BT::NodeStatus tick() override
    {
      bool is_in_battle = subscriber_.msgGetter<rm_msgs::GameStatus>(perception::Subscriber::TopicId::GAME_STATUS).message.game_progress == rm_msgs::GameStatus::IN_BATTLE;
      BT::NodeStatus status = is_in_battle == true ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      return status;
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsClientMapUpdate : public BT::ConditionNode
  {
  public:
    IsClientMapUpdate(const std::string& name, const BT::NodeConfig& config,
                      perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::OutputPort<int>("chassis_mode")};
    }

    BT::NodeStatus tick() override
    {
      bool is_update = ros::Time::now() - subscriber_.msgGetter<rm_msgs::ClientMapSendData>(perception::Subscriber::TopicId::CLIENT_MAP_SEND_DATA).stamp < ros::Duration(0.5);
      if (is_update == true)
      {
        uint8_t client_map_data = subscriber_.msgGetter<rm_msgs::ClientMapSendData>(perception::Subscriber::TopicId::CLIENT_MAP_SEND_DATA).message.command_keyboard;
        switch (client_map_data)
        {
        case rm_msgs::ClientMapSendData::KEY_A :
          setOutput("chassis_mode",19);
          break;
        case rm_msgs::ClientMapSendData::KEY_S :
          setOutput("chassis_mode",14);
          break;
        case rm_msgs::ClientMapSendData::KEY_D :
          setOutput("chassis_mode",13);
          break;
        default :
          ROS_ERROR("input keyboard command is wrong in IsClientMapUpdate");
        }
      }
      BT::NodeStatus status = is_update ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
      return status;
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsSentryHpUrgent : public BT::ConditionNode
  {
  public:
    IsSentryHpUrgent(const std::string& name, const BT::NodeConfig& config,
                     perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("trigger_blood_return_hp")};
    }

    BT::NodeStatus tick() override
    {
      int trigger_hp;
      if (!getInput("trigger_blood_return_hp", trigger_hp))
      {
        ROS_ERROR("BT can not access key name [trigger_blood_return_hp] , default value is 30");
        trigger_hp = 30;
      }

      const auto hp_msg = subscriber_.msgGetter<rm_msgs::GameRobotStatus>(
          perception::Subscriber::TopicId::GAME_ROBOT_STATUS);

      if (ros::Time::now() - hp_msg.stamp <= ros::Duration(1.0))
      {
        const int remain_hp = static_cast<int>(hp_msg.message.remain_hp);
        const int max_hp = static_cast<int>(hp_msg.message.max_hp);

        if (remain_hp < trigger_hp)
          latched_ = true;
        else if (max_hp > 0 && remain_hp >= max_hp)
          latched_ = false;
      }

      return latched_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

  private:
    perception::Subscriber& subscriber_;
    bool latched_{false};
  };

  class IsNeedAvoidDrone : public BT::ConditionNode //TODO : 未完成逻辑
  {
  public:
    IsNeedAvoidDrone(const std::string& name, const BT::NodeConfig& config) : ConditionNode(name, config)
    {
    }

    BT::NodeStatus tick() override
    {
      return BT::NodeStatus::SUCCESS;
    }

  private:
  };

  class IsNeedDefenseBase : public BT::ConditionNode //TODO : 未完成逻辑
  {
  public:
    IsNeedDefenseBase(const std::string& name, const BT::NodeConfig& config) : ConditionNode(name, config)
    {
    }

    BT::NodeStatus tick() override
    {
      return BT::NodeStatus::SUCCESS;
    }

  private:
  };

  class IsTimeRangeCondition : public BT::ConditionNode
  {
  public:
    IsTimeRangeCondition(const std::string& name, const BT::NodeConfig& config,
                         perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<double>("min_time"),
        BT::InputPort<double>("max_time"),
        BT::InputPort<double>("game_total_time")
      };
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<double> min_time = getInput<double>("min_time");
      BT::Expected<double> max_time = getInput<double>("max_time");
      double game_total_time;
      if (!getInput("game_total_time", game_total_time))
      {
        ROS_ERROR("BT can not access key name [game_total_time] , default value is 420.0");
        game_total_time = 420.0;
      }
      double present_time = game_total_time - subscriber_.msgGetter<rm_msgs::GameStatus>(perception::Subscriber::TopicId::GAME_STATUS).message.stage_remain_time;

      if (present_time >= min_time.value() && present_time <= max_time.value())
      {
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsDefenseBuffBelowTheThreshold : public BT::ConditionNode //TODO : 未完成逻辑
  {
  public:
    IsDefenseBuffBelowTheThreshold(const std::string& name, const BT::NodeConfig& config) : ConditionNode(name, config)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("defense_buff_threshold")};
    }

    BT::NodeStatus tick() override
    {
      return BT::NodeStatus::SUCCESS;
    }

  private:
  };

  class IsOwnOutpostHpBeyondTheValue : public BT::ConditionNode
  {
  public:
    IsOwnOutpostHpBeyondTheValue(const std::string& name, const BT::NodeConfig& config,
                                 perception::Subscriber& subscriber) : ConditionNode(name, config),
                                                                       subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("outpost_hp_threshold")};
    }

    BT::NodeStatus tick() override
    {
      int threshold;
      if (!getInput("outpost_hp_threshold", threshold))
      {
        ROS_ERROR("BT can not access key name [outpost_hp_threshold] , default value is 800");
        threshold = 800;
      }
      BT::NodeStatus status = subscriber_.msgGetter<rm_msgs::GameRobotHp>(perception::Subscriber::TopicId::GAME_ROBOT_HP).message.ally_outpost_hp > threshold
                                ? BT::NodeStatus::SUCCESS
                                : BT::NodeStatus::FAILURE;
      return status;
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsInOwnHalfArea : public BT::ConditionNode //TODO : 未完成逻辑
  {
  public:
    IsInOwnHalfArea(const std::string& name, const BT::NodeConfig& config) : ConditionNode(name, config)
    {
    }

    BT::NodeStatus tick() override
    {
      return BT::NodeStatus::SUCCESS;
    }

  private:
  };

  class IsBulletsRemain : public BT::ConditionNode
  {
  public:
    IsBulletsRemain(const std::string& name, const BT::NodeConfig& config,
                    perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::OutputPort<bool>("is_need_get_bullet")};
    }

    BT::NodeStatus tick() override
    {
      uint16_t remain_bullet = subscriber_.msgGetter<rm_msgs::BulletAllowance>(perception::Subscriber::TopicId::BULLET_ALLOWANCE).message.bullet_allowance_num_17_mm;
      if (remain_bullet > 0 &&
        remain_bullet < 2000 == true)
      {
        setOutput<bool>("is_need_get_bullet",false);
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        setOutput<bool>("is_need_get_bullet",true);
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class CheckTargetType : public BT::ConditionNode //若探测到的目标与给定的目标相同，则返回success，否则返回failure
  {
  public:
    CheckTargetType(const std::string& name, const BT::NodeConfig& config,
                    perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("track_id")};
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<int> track_id = getInput<int>("track_id");

      if (track_id.value() == subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).message.id)
      {
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsHasEngineerMarked : public BT::ConditionNode
  {
  public:
    IsHasEngineerMarked(const std::string& name, const BT::NodeConfig& config,
                        perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    BT::NodeStatus tick() override
    {
      bool has_engineer_marked = subscriber_.msgGetter<rm_msgs::RadarToSentry>(perception::Subscriber::TopicId::RADAR_TO_SENTRY_DATA).message.engineer_marked;
      return has_engineer_marked == true ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsEngineerAlive : public BT::ConditionNode
  {
  public:
    IsEngineerAlive(const std::string& name, const BT::NodeConfig& config,
                    perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    BT::NodeStatus tick() override
    {
      if (subscriber_.msgGetter<rm_msgs::GameRobotHp>(perception::Subscriber::TopicId::GAME_ROBOT_HP).message.ally_2_robot_hp > 0)
        return BT::NodeStatus::SUCCESS;
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsHeroInTrapezoid : public BT::ConditionNode
  {
  public:
    IsHeroInTrapezoid(const std::string &name , const BT::NodeConfig &config , perception::Subscriber &subscriber , tools::MiniMapTools &mini_map_tools , tools::NavigationTools &navigation_tools) : ConditionNode(name,config) , subscriber_(subscriber) , mini_map_tools_(mini_map_tools) , navigation_tools_(navigation_tools)
    {

    }

    BT::NodeStatus tick() override
    {
      geometry_msgs::PoseStamped hero_pose;
      geometry_msgs::Point hero_point;
      mini_map_tools_.targetPoseTransform(subscriber_.msgGetter<rm_msgs::RobotsPositionData>(perception::Subscriber::TopicId::ROBOT_POSITION).message.hero_x,subscriber_.msgGetter<rm_msgs::RobotsPositionData>(perception::Subscriber::TopicId::ROBOT_POSITION).message.hero_y,&hero_pose);
      hero_point.x = hero_pose.pose.position.x;
      hero_point.y = hero_pose.pose.position.y;
      std::unordered_set<std::string> area_names = navigation_tools_.determinePolygonsInWhich(hero_point);
      if (area_names.count("trapezoid_area") != 0)
      {
        return BT::NodeStatus::SUCCESS;
      }else
      {
        return BT::NodeStatus::FAILURE;
      }
    }
  private:
    perception::Subscriber &subscriber_;
    tools::MiniMapTools &mini_map_tools_;
    tools::NavigationTools &navigation_tools_;
  };

  class IsOwnFortressBeenCap : public BT::ConditionNode
  {
  public:
    IsOwnFortressBeenCap(const std::string &name ,const BT::NodeConfig &config , perception::Subscriber &subscriber) : ConditionNode(name , config) , subscriber_(subscriber)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("capture_status")};
    }

    BT::NodeStatus tick() override
    {
  //     BT::Expected<int> input_value =  getInput<int>("capture_status");
  //     int is_our_robot_capture = input_value.value();
  //     //uint8_t fortress_point_state = subscriber_.msgGetter<rm_msgs::EventData>(perception::Subscriber::TopicId::EVENT_DATA).message.fortress_point_state;
  //     if (is_our_robot_capture == 1)//被己方占领
  //     {
  //       if (fortress_point_state == 1)
  //       {
  //         return BT::NodeStatus::SUCCESS;
  //       }else
  //       {
  //         return BT::NodeStatus::FAILURE;
  //       }
  //     }else if (is_our_robot_capture == 2)//被对方占领
  //     {
  //       if (fortress_point_state == 2)
  //       {
  //         return BT::NodeStatus::SUCCESS;
  //       }else
  //       {
  //         return BT::NodeStatus::FAILURE;
  //       }
  //     }else if (is_our_robot_capture == 3)//被双方占领
  //     {
  //       if (fortress_point_state == 3)
  //       {
  //         return BT::NodeStatus::SUCCESS;
  //       }else
  //       {
  //         return BT::NodeStatus::FAILURE;
  //       }
  //     }else
  //     {
  //       return BT::NodeStatus::SKIPPED;
  //     }
     }
  private:
     perception::Subscriber &subscriber_;
  };

  class IsOutpostAlive : public BT::ConditionNode
  {
  public:
    IsOutpostAlive(const std::string& name, const BT::NodeConfig& config,
                   perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    BT::NodeStatus tick() override
    {
      if (subscriber_.msgGetter<rm_msgs::GameRobotHp>(perception::Subscriber::TopicId::GAME_ROBOT_HP).message.ally_outpost_hp > 0)
      {
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber& subscriber_;
  };

  class IsTrackLoss : public BT::ConditionNode
  {
  public:
    IsTrackLoss(const std::string& name, const BT::NodeConfig& config) : ConditionNode(name, config)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {
        BT::InputPort<ros::Time>("last_track_time"), //该值应当在进入track的时候被更新
          BT::InputPort<double>("lost_track_tolerant_sec") //该值应在参数文件中加载
      };
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<ros::Time> last_track_time_value = getInput<ros::Time>("last_track_time");
      ros::Time last_track_time = last_track_time_value.value();
      BT::Expected<double> lost_track_tolerant_sec_value = getInput<double>("lost_track_tolerant_sec");
      double lost_track_tolerant_sec = lost_track_tolerant_sec_value.value();

      if (ros::Time::now() - last_track_time > ros::Duration(lost_track_tolerant_sec))
      {
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }
  private:
  };

  class CheckGimbalMode : public BT::ConditionNode // 若实际的云台模式和给定的云台模式相同，则返回success，否则返回failure
  {
  public:
    CheckGimbalMode(const std::string& name, const BT::NodeConfig& config,
                    BT::Blackboard& blackboard) : ConditionNode(name, config)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<int>("gimbal_mode"),  //该端口应绑定到实际的mode上面
                BT::InputPort<int>("expected_gimbal_mode")}; //该端口应绑定到期望的mode上面，一般为动态输入
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<int> gimbal_mode = getInput<int>("gimbal_mode");
      gimbal_mode_ = gimbal_mode.value();

      BT::Expected<int> expected_gimbal_mode = getInput<int>("expected_gimbal_mode");
      if (expected_gimbal_mode.value() == gimbal_mode_)
      {
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    int gimbal_mode_;
  };

  class IsNeedInverseGimbal : public BT::ConditionNode
  {
  public:
    IsNeedInverseGimbal(const std::string& name, const BT::NodeConfig& config, BT::Blackboard& blackboard,
                        perception::Subscriber& subscriber) : BT::ConditionNode(name, config),
                                                              subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<std::vector<uint8_t>>("aim_priority"),
                  BT::InputPort<types::EnemyInvincibleTable>("enemy_invincible_table"),
                        BT::OutputPort<bool>("is_track_lock_gimbal"),
                        BT::InputPort<bool>("is_mission_lock_gimbal")};
    }

    BT::NodeStatus tick() override
    {
      if (getInput<bool>("is_mission_lock_gimbal").value() == true)
      {
        return BT::NodeStatus::FAILURE;
      }

      if (ros::Time::now() - last_inverse_time_ < ros::Duration(0.5))
      {
        setOutput<bool>("is_track_lock_gimbal",true);
        return BT::NodeStatus::SUCCESS;
      }

      std::vector<uint8_t> aim_priority;
      if (!getInput<std::vector<uint8_t>>("aim_priority", aim_priority))
      {
        ROS_ERROR("[BT] IsNeedInverseGimbal can not read input [aim_priority]");
        return BT::NodeStatus::FAILURE;
      }

      types::EnemyInvincibleTable enemy_table;
      if (!getInput<types::EnemyInvincibleTable>("enemy_invincible_table", enemy_table))
      {
        ROS_ERROR("[BT] IsNeedInverseGimbal can not read input [enemy_invincible_table]");
        return BT::NodeStatus::FAILURE;
      }
      const auto life_info = [&enemy_table](const int id) -> const types::EnemyInvincibleInfo*
      {
        switch (id)
        {
        case 1: return &enemy_table.hero;
        case 2: return &enemy_table.engineer;
        case 3: return &enemy_table.infantry_3;
        case 4: return &enemy_table.infantry_4;
        case 5: return &enemy_table.aerial;
        case 7: return &enemy_table.sentry;
        default: return nullptr;
        }
      };

      const auto& detections = subscriber_.msgGetter<rm_msgs::BackData>(
          perception::Subscriber::TopicId::BACK_DATA).message.targets;

      if (detections.empty() || (ros::Time::now() - subscriber_.msgGetter<rm_msgs::BackData>(
          perception::Subscriber::TopicId::BACK_DATA).stamp).toSec() > 1.0)
      {
        return BT::NodeStatus::FAILURE;
      }

      int candidate_id = 0;
      uint8_t candidate_priority = 0;
      for (const auto& detection : detections)
      {
        if (detection.id < 1 || static_cast<size_t>(detection.id) > aim_priority.size())
        {
          continue;
        }
        const types::EnemyInvincibleInfo* info = life_info(detection.id);
        if (info != nullptr && info->state != types::EnemyInvincibleState::ALIVE) //不是alive的时候跳过
        {
          continue;
        }
        const uint8_t priority = aim_priority[detection.id - 1];
        if (priority > candidate_priority)
        {
          candidate_priority = priority;
          candidate_id = detection.id;
        }
      }
      if (candidate_id == 0)
      {
        return BT::NodeStatus::FAILURE;
      }

      const int track_id = subscriber_.msgGetter<rm_msgs::TrackData>(
          perception::Subscriber::TopicId::TRACK_DATA).message.id;
      uint8_t track_priority = 0;
      if (track_id >= 1 && static_cast<size_t>(track_id) <= aim_priority.size())
      {
        track_priority = aim_priority[track_id - 1];
      }

      if (candidate_priority > track_priority)
      {
        ROS_INFO_THROTTLE(0.5, "[BT] IsNeedInverseGimbal: back_id=%d prio=%d > track_id=%d prio=%d",
                          candidate_id, static_cast<int>(candidate_priority),
                          track_id, static_cast<int>(track_priority));
        last_inverse_time_ = ros::Time::now();
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::FAILURE;
    }

  private:
    perception::Subscriber& subscriber_;
    ros::Time last_inverse_time_;
  };

  class IsTargetEffective : public BT::ConditionNode
  {
  public:
    IsTargetEffective(const std::string& name, const BT::NodeConfig& config,
                      perception::Subscriber& subscriber) : ConditionNode(name, config), subscriber_(subscriber)
    {
    }

    static BT::PortsList providedPorts()
    {
      return {BT::OutputPort<bool>("is_track_lock_gimbal"), //用于在进入track模式的时候锁定云台不再自转
                   BT::InputPort<types::EnemyInvincibleTable>("enemy_invincible_table"),
                      BT::InputPort<bool>("is_mission_lock_gimbal")};
    }

    BT::NodeStatus tick() override
    {
      if (getInput<bool>("is_mission_lock_gimbal").value() == true)
      {
        return BT::NodeStatus::FAILURE;
      }

      const auto track = subscriber_.msgGetter<rm_msgs::TrackData>(
          perception::Subscriber::TopicId::TRACK_DATA);
      const int track_id = track.message.id;
      const bool track_fresh = ros::Time::now() - track.stamp <= ros::Duration(1.0);
      if (track_id == 0 || !track_fresh)
      {
        if (ros::Time::now() - last_track_time_ > ros::Duration(0.3))
        {
          return BT::NodeStatus::FAILURE;
        }
        setOutput<bool>("is_track_lock_gimbal",true);
        return BT::NodeStatus::SUCCESS;
      }

      types::EnemyInvincibleTable enemy_table;
      if (!getInput<types::EnemyInvincibleTable>("enemy_invincible_table", enemy_table))
      {
        ROS_ERROR("[BT] IsTargetEffective can not read input [enemy_invincible_table]");
        return BT::NodeStatus::FAILURE;
      }

      const types::EnemyInvincibleInfo* info = nullptr;
      switch (track_id)
      {
      case 1: info = &enemy_table.hero; break;
      case 2: info = &enemy_table.engineer; break;
      case 3: info = &enemy_table.infantry_3; break;
      case 4: info = &enemy_table.infantry_4; break;
      case 5: info = &enemy_table.aerial; break;
      case 6: info = &enemy_table.sentry; break;
      default: break;
      }

      if (info != nullptr && info->state != types::EnemyInvincibleState::ALIVE)
      {
        return BT::NodeStatus::FAILURE;
      }

      setOutput<bool>("is_track_lock_gimbal",true);
      last_track_time_ = ros::Time::now();
      return BT::NodeStatus::SUCCESS;
    }

  private:
    perception::Subscriber& subscriber_;
    ros::Time last_track_time_;
  };

  class IsPoseValid : public BT::ConditionNode
  {
  public:
    IsPoseValid(const std::string &name , const BT::NodeConfig &config ,perception::TfAccessor &tf_accessor) : ConditionNode(name,config) , tf_accessor_(tf_accessor)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<std::vector<double>>("map_bounds")};
    }

    BT::NodeStatus tick() override
    {
      std::vector<double> map_bounds;
      getInput("map_bounds",map_bounds);
      geometry_msgs::TransformStamped cur_in_map =  tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,perception::TfAccessor::FrameId::BASE_LINK);
      for (int i = 0; i < map_bounds.size(); i++)
      {
        if (!std::isfinite(map_bounds[i]))
        {
          ROS_ERROR("map_bounds[%d] must be in finite", i);
          return BT::NodeStatus::FAILURE;
        }
      }
      if ((tools::isBetween(cur_in_map.transform.translation.x,map_bounds[0],map_bounds[1]) ||
        tools::isBetween(cur_in_map.transform.translation.y,map_bounds[2],map_bounds[3]) ||
        tools::isBetween(cur_in_map.transform.translation.z,map_bounds[4],map_bounds[5])) == false)
      {
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::SUCCESS;
    }
  private:
    perception::TfAccessor &tf_accessor_;
  };

  class IsRemoteControlTurnOn : public BT::ConditionNode
  {
  public:
    IsRemoteControlTurnOn(const std::string &name , const BT::NodeConfig &config , perception::Subscriber &subscriber , tools::ControllerTools &controller_tools) : ConditionNode(name , config) , subscriber_(subscriber) , controller_tools_(controller_tools)
    {

    }

    BT::NodeStatus tick() override
    {
      if (ros::Time::now() - subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.stamp < ros::Duration(1.0))
      {
        // 校准由 XML 中的 StartCalibrationController / StopCalibrationController 显式控制，此处不再调用 calibrate()
        return BT::NodeStatus::SUCCESS;
      }
      else
      {
        return BT::NodeStatus::FAILURE;
      }
    }

  private:
    perception::Subscriber &subscriber_;
    tools::ControllerTools &controller_tools_;
  };

  class IsAllowChase : public BT::ConditionNode
  {
  public:
    IsAllowChase(const std::string &name , const BT::NodeConfig &config , tools::NavigationTools &navigation_tools , tools::MiniMapTools &mini_map_tools , perception::Subscriber &subscriber , perception::TfAccessor &tf_accessor , invincible_detection::EnemyInvincibilityManager &enemy_hp_state_tracker) : ConditionNode(name , config) , navigation_tools_(navigation_tools) , mini_map_tools_(mini_map_tools) , subscriber_(subscriber) , tf_accessor_(tf_accessor) , enemy_hp_state_tracker_(enemy_hp_state_tracker)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<double>("game_total_time"),
                  BT::InputPort<bool>("enable_chase"),
                  BT::InputPort<std::vector<chase_policy::ChaseRestrictedZoneConfig>>("chase_restricted_zones"),
                      BT::OutputPort<chase_policy::ChaseJudgeResult>("chase_judge_result"),
                      BT::InputPort<bool>("is_mission_lock_gimbal")};
    }

    BT::NodeStatus tick() override
    {
      bool is_mission_lock_gimbal = false;
      getInput<bool>("is_mission_lock_gimbal",is_mission_lock_gimbal);
      if (is_mission_lock_gimbal == true)
      {
        return BT::NodeStatus::FAILURE;
      }

      double present_time = getInput<double>("game_total_time").value() - subscriber_.msgGetter<rm_msgs::GameStatus>(perception::Subscriber::TopicId::GAME_STATUS).message.stage_remain_time;

      geometry_msgs::TransformStamped cur_in_map;
      geometry_msgs::TransformStamped odom2map;
      try
      {
        cur_in_map = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,
                                                 perception::TfAccessor::FrameId::BASE_LINK);
        odom2map = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,
                                                    perception::TfAccessor::FrameId::ODOM);
      }
      catch (const tf2::TransformException& ex)
      {
        ROS_WARN_THROTTLE(0.5, "[BT] IsAllowChase tf failed: %s", ex.what());
        setOutput<chase_policy::ChaseJudgeResult>("chase_judge_result", chase_policy::ChaseJudgeResult::PROHIBITED);
        if (!has_last_result_ || last_result_ != chase_policy::ChaseJudgeResult::PROHIBITED)
          ROS_INFO_STREAM("[BT][chase] gate result=PROHIBITED reason=tf_failed err=" << ex.what());
        else
          ROS_INFO_STREAM_THROTTLE(1.0, "[BT][chase] gate result=PROHIBITED reason=tf_failed");
        last_result_ = chase_policy::ChaseJudgeResult::PROHIBITED;
        has_last_result_ = true;
        return BT::NodeStatus::FAILURE;
      }
      geometry_msgs::Point cur_position; //当前自身位置
      geometry_msgs::Point target_position; //目标位置
      cur_position.x = cur_in_map.transform.translation.x;
      cur_position.y = cur_in_map.transform.translation.y;
      cur_position.z = cur_in_map.transform.translation.z;
      target_position = subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).message.position;
      tf2::doTransform(target_position,target_position,odom2map);

      static constexpr double kLosQueryPeriod = 0.2; // 5 Hz
      const ros::Time los_now = ros::Time::now();
      if (los_now - los_last_query_ > ros::Duration(kLosQueryPeriod))
      {
        los_blocked_ = navigation_tools_.segmentCrossesObstacle(
            target_position.x, target_position.y, cur_position.x, cur_position.y);
        los_last_query_ = los_now;
      }

      std::unordered_set<std::string> cur_area_names = navigation_tools_.determinePolygonsInWhich(cur_position);
      std::unordered_set<std::string> target_area_names = navigation_tools_.determinePolygonsInWhich(target_position);

      chase_policy::ChaseGateInput chase_gate_input;
      getInput<bool>("enable_chase", chase_gate_input.enabled);
      chase_gate_input.staying_area_names = cur_area_names;
      chase_gate_input.target_area_names = target_area_names;
      chase_gate_input.present_game_time = present_time;
      chase_gate_input.target_attackable = enemy_hp_state_tracker_.snapshot(subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).message.id,ros::Time::now()).state == invincible_detection::EnemyInvincibleState::ALIVE;
      chase_gate_input.line_of_sight_blocked = los_blocked_;

      //------------处理己方机器人是否在目标区域的判断--------------
      const auto& pos = subscriber_.msgGetter<rm_msgs::RobotsPositionData>(perception::Subscriber::TopicId::ROBOT_POSITION).message;
      const auto& hp  = subscriber_.msgGetter<rm_msgs::GameRobotHp>(perception::Subscriber::TopicId::GAME_ROBOT_HP).message;

      const auto sample = [&](types::RobotType t) -> std::tuple<float, float, uint16_t> {
        switch (t) {
        case types::RobotType::HERO:       return { pos.hero_x,       pos.hero_y,       hp.ally_1_robot_hp };
        case types::RobotType::ENGINEER:   return { pos.engineer_x,   pos.engineer_y,   hp.ally_2_robot_hp };
        case types::RobotType::STANDARD_3: return { pos.standard_3_x, pos.standard_3_y, hp.ally_3_robot_hp };
        case types::RobotType::STANDARD_4: return { pos.standard_4_x, pos.standard_4_y, hp.ally_4_robot_hp };
        default: return { 0.0f, 0.0f, 0 };
        }
      };

      // bool ally_in_target_area = false;
      bool ally_in_middle_area = false;
      for (const types::RobotType t : { types::RobotType::HERO, types::RobotType::ENGINEER,
                                        types::RobotType::STANDARD_3, types::RobotType::STANDARD_4 })
      {
        const auto [x, y, h] = sample(t); // 结构化绑定拆出 x/y/hp
        if (h <= 0) continue;
        geometry_msgs::PoseStamped pose;
        mini_map_tools_.targetPoseTransform(x, y, &pose);
        geometry_msgs::Point point;
        point.x = pose.pose.position.x;
        point.y = pose.pose.position.y;
        point.z = 0.0;

        const std::unordered_set<std::string> ally_area_names = navigation_tools_.determinePolygonsInWhich(point);
        if (ally_area_names.count("middle_area") != 0)
        {
          ally_in_middle_area = true;
          break;
        }
        // bool ally_shares_target_area = false;
        // for (const auto& ally_area_name : ally_area_names)
        // {
        //   if (chase_gate_input.target_area_names.count(ally_area_name) != 0)
        //   {
        //     ally_shares_target_area = true;
        //     break;
        //   }
        // }
        // if (ally_shares_target_area) //己方机器人所处的区域和目标追击区域相同
        // {
        //   ally_in_target_area = true;
        //   break;
        // }
      }
      // chase_gate_input.ally_in_target_area = ally_in_target_area;
      chase_gate_input.ally_in_middle_area = ally_in_middle_area;

      std::vector<chase_policy::ChaseRestrictedZoneConfig> restricted_zone_configs;
      if (!getInput<std::vector<chase_policy::ChaseRestrictedZoneConfig>>("chase_restricted_zones", restricted_zone_configs))
        ROS_WARN_THROTTLE(2.0, "[BT][chase] can not read chase_restricted_zones, use empty config");

      chase_policy::ChaseGateDebug debug;
      const chase_policy::ChaseJudgeResult result =
          chase_policy::chaseGateAllows(chase_gate_input, restricted_zone_configs, &debug);

      if (!setOutput<chase_policy::ChaseJudgeResult>("chase_judge_result", result))
        ROS_WARN_THROTTLE(2.0, "[BT][chase] setOutput chase_judge_result failed, check XML binding");

      const bool changed = !has_last_result_ || result != last_result_;
      last_result_ = result;
      has_last_result_ = true;

      const double track_age = ros::Time::now().toSec() -
          subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).stamp.toSec();
      const char* zone = debug.matched_zone.empty() ? "-" : debug.matched_zone.c_str();
      const char* result_name = chaseResultToString(result);

      if (changed)
      {
        ROS_INFO_STREAM("[BT][chase] gate result=" << result_name
                        << " reason=" << debug.reason
                        << " zone=" << zone);
        ROS_INFO_STREAM("[BT][chase]   flags enabled=" << chase_gate_input.enabled
                        << " track_age=" << track_age
                        << "s attackable=" << chase_gate_input.target_attackable
                        << " ally_mid=" << chase_gate_input.ally_in_middle_area
                        << " los=" << chase_gate_input.line_of_sight_blocked);
        ROS_INFO_STREAM("[BT][chase]   robot=(" << cur_position.x << "," << cur_position.y
                        << ") areas=" << formatAreaSet(cur_area_names)
                        << " target=(" << target_position.x << "," << target_position.y
                        << ") areas=" << formatAreaSet(target_area_names));
        ROS_INFO_STREAM("[BT][chase]   restricted_zones=" << restricted_zone_configs.size()
                        << " matched=" << zone);
      }
      else
      {
        ROS_INFO_STREAM_THROTTLE(1.0, "[BT][chase] gate result=" << result_name
                                 << " reason=" << debug.reason
                                 << " zone=" << zone
                                 << " track_age=" << track_age
                                 << "s attackable=" << chase_gate_input.target_attackable
                                 << " ally_mid=" << chase_gate_input.ally_in_middle_area
                                 << " los=" << chase_gate_input.line_of_sight_blocked);
      }

      if (result == chase_policy::ChaseJudgeResult::PROHIBITED)
      {
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::SUCCESS;
    }

  private:
    static const char* chaseResultToString(chase_policy::ChaseJudgeResult result)
    {
      switch (result)
      {
      case chase_policy::ChaseJudgeResult::ALLOW:
        return "ALLOW";
      case chase_policy::ChaseJudgeResult::RESTRICTED:
        return "RESTRICTED";
      default:
        return "PROHIBITED";
      }
    }

    static std::string formatAreaSet(const std::unordered_set<std::string>& areas)
    {
      std::string formatted = "[";
      bool first = true;
      for (const auto& area : areas)
      {
        if (!first)
          formatted += ",";
        formatted += area;
        first = false;
      }
      formatted += "]";
      return formatted;
    }

    chase_policy::ChaseJudgeResult last_result_{chase_policy::ChaseJudgeResult::PROHIBITED};
    bool has_last_result_{false};
    bool los_blocked_{false};
    ros::Time los_last_query_{};
    tools::NavigationTools &navigation_tools_;
    tools::MiniMapTools &mini_map_tools_;
    perception::Subscriber &subscriber_;
    perception::TfAccessor &tf_accessor_;
    invincible_detection::EnemyInvincibilityManager &enemy_hp_state_tracker_;
  };

  class IsRobotInArea : public BT::ConditionNode
  {
  public:
    IsRobotInArea(const std::string& name, const BT::NodeConfig& config,
                  perception::TfAccessor& tf_accessor, tools::NavigationTools& navigation_tools)
      : ConditionNode(name, config), tf_accessor_(tf_accessor), navigation_tools_(navigation_tools)
    {
    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("area_name") };
    }

    BT::NodeStatus tick() override
    {
      ROS_INFO_THROTTLE(0.5,"IsRobotInArea");
      const std::string area_name = getInput<std::string>("area_name").value();
      geometry_msgs::TransformStamped cur_in_map = tf_accessor_.getTfTransform(
          perception::TfAccessor::FrameId::MAP, perception::TfAccessor::FrameId::BASE_LINK);
      geometry_msgs::Point cur;
      cur.x = cur_in_map.transform.translation.x;
      cur.y = cur_in_map.transform.translation.y;
      cur.z = cur_in_map.transform.translation.z;
      return navigation_tools_.determinePolygonsInWhich(cur).count(area_name) != 0
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::FAILURE;
    }

  private:
    perception::TfAccessor& tf_accessor_;
    tools::NavigationTools& navigation_tools_;
  };

  class IsPassingHole : public BT::ConditionNode
  {
  public:
    IsPassingHole(const std::string &name , const BT::NodeConfig &config , tools::NavigationTools &navigation_tools , perception::Subscriber &subscriber) : ConditionNode(name , config) , navigation_tools_(navigation_tools) , subscriber_(subscriber)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color"),
               BT::OutputPort<std::string>("hole_name"),
               BT::OutputPort<bool>("is_forward_hole"),
                  BT::InputPort<bool>("is_across_hole")}; //代表是否正在过洞，由GotoAcrossHolePoint给出，在到达第一个过洞点，未到达第二个过洞点时为true
    }

    BT::NodeStatus tick() override
    {
      const bool is_across_hole = getInput<bool>("is_across_hole").value();
      if (is_across_hole == true)
      {
        return BT::NodeStatus::SUCCESS;
      }

      auto path = subscriber_.msgGetter<nav_msgs::Path>(perception::Subscriber::TopicId::PLAN);
      if (ros::Time::now() - path.stamp > ros::Duration(0.3))
      {
        ROS_ERROR("IsPassingHole can not get path !!!");
        return BT::NodeStatus::FAILURE;
      }

      if (path.message.poses.size() <= 2)
      {
        ROS_ERROR("IsPassingHole path is too small !!! size <= 2");
        return BT::NodeStatus::FAILURE;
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
      if (!getInput<std::string>("robot_color", robot_color))
      {
        ROS_ERROR("[BT] IsPassingHole can not read input [robot_color]");
        return BT::NodeStatus::FAILURE;
      }

      std::string hole_name;
      bool is_forward_hole{};
      if (!navigation_tools_.determineHoleToCross(path_points, robot_color, hole_name, is_forward_hole))
      {
        return BT::NodeStatus::FAILURE;
      }

      setOutput<std::string>("hole_name", hole_name);
      setOutput<bool>("is_forward_hole", is_forward_hole);
      ROS_INFO_THROTTLE(0.5, "[BT] IsPassingHole: hole=%s forward=%d",
                        hole_name.c_str(), static_cast<int>(is_forward_hole));
      return BT::NodeStatus::SUCCESS;
    }

  private:
    tools::NavigationTools &navigation_tools_;
    perception::Subscriber &subscriber_;
  };

  class IsAllowAttack : public BT::ConditionNode
  {
  public:
    IsAllowAttack(const std::string &name , const BT::NodeConfig &config , perception::Subscriber &subscriber, tools::MiniMapTools &mini_map_tools , tools::NavigationTools &navigation_tools) : ConditionNode(name ,config) , subscriber_(subscriber), mini_map_tools_(mini_map_tools) ,navigation_tools_(navigation_tools)
    {

    }

    BT::NodeStatus tick() override
    {
      rm_msgs::EventData event_data = subscriber_.msgGetter<rm_msgs::EventData>(perception::Subscriber::TopicId::EVENT_DATA).message;

      const auto& pos = subscriber_.msgGetter<rm_msgs::RobotsPositionData>(perception::Subscriber::TopicId::ROBOT_POSITION).message;
      const auto& hp  = subscriber_.msgGetter<rm_msgs::GameRobotHp>(perception::Subscriber::TopicId::GAME_ROBOT_HP).message;

      const auto sample = [&](types::RobotType t) -> std::tuple<float, float, uint16_t> {
        switch (t) {
        case types::RobotType::HERO:       return { pos.hero_x,       pos.hero_y,       hp.ally_1_robot_hp };
        case types::RobotType::STANDARD_3: return { pos.standard_3_x, pos.standard_3_y, hp.ally_3_robot_hp };
        default: return { 0.0f, 0.0f, 0 };
        }
      };

      bool ally_in_middle_area = false;
      for (const types::RobotType t : { types::RobotType::HERO, types::RobotType::STANDARD_3 })
      {
        const auto [x, y, h] = sample(t); // 结构化绑定拆出 x/y/hp
        if (h <= 0) continue;
        geometry_msgs::PoseStamped pose;
        mini_map_tools_.targetPoseTransform(x, y, &pose);
        geometry_msgs::Point point;
        point.x = pose.pose.position.x;
        point.y = pose.pose.position.y;
        point.z = 0.0;

        const std::unordered_set<std::string> ally_area_names = navigation_tools_.determinePolygonsInWhich(point);
        if (ally_area_names.count("middle_area") != 0)
        {
          ally_in_middle_area = true;
          break;
        }
      }
      if (event_data.central_point_state == 1 && ally_in_middle_area == true) //被己方占领且中央增益点有队友
      {
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::FAILURE;
    }

  private:
    perception::Subscriber &subscriber_;
    tools::MiniMapTools &mini_map_tools_;
    tools::NavigationTools &navigation_tools_;
  };

  class IsAllowDefend : public BT::ConditionNode
  {
  public:
    IsAllowDefend(const std::string &name , const BT::NodeConfig &config , perception::Subscriber &subscriber) : ConditionNode(name ,config) , subscriber_(subscriber)
    {

    }

    BT::NodeStatus tick() override
    {
      rm_msgs::EventData event_data = subscriber_.msgGetter<rm_msgs::EventData>(perception::Subscriber::TopicId::EVENT_DATA).message;
      if (event_data.central_point_state == 2) //被对方占领
      {
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::FAILURE;
    }

  private:
    perception::Subscriber &subscriber_;
  };
}

#endif //NEW_BEHAVIOR_TREE_CONDITION_NODE_H

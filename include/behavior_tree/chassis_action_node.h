//
// Created by root on 2026/3/5.
//

#ifndef NEW_BEHAVIOR_TREE_CHASSIS_ACTION_NODE_H
#define NEW_BEHAVIOR_TREE_CHASSIS_ACTION_NODE_H

#include <behaviortree_cpp/condition_node.h>
#include <rm_common/decision/controller_manager.h>
#include <angles/angles.h>
#include <cmath>

#include "behaviortree_cpp/action_node.h"
#include "common/tools.h"
#include "common/chase_policy.h"
#include "service_processor/SearchEnablePoint.h"

namespace chassis
{
  class ChassisSlowGyro : public BT::StatefulActionNode  // 用于赛前的慢速小陀螺
  {
  public:
    ChassisSlowGyro(const std::string &name ,const BT::NodeConfig &config  , tools::CmdTools & cmd_tools) : BT::StatefulActionNode(name,config) , cmd_tools_(cmd_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<double>("slow_gyro_vel_scale"),
                BT::InputPort<double>("slow_gyro_bias")};
    }

    BT::NodeStatus onStart() override
    {
      BT::Expected<double> msg = getInput<double>("slow_gyro_vel_scale");
      // Check if expected is valid. If not, throw its error
      if (!msg)
      {
        throw BT::RuntimeError("missing required input [slow_gyro_vel_scale]: ",
                                msg.error() );
      }
      slow_gyro_vel_scale_ = msg.value();
      slow_gyro_bias_ = getInput<double>("slow_gyro_bias").value();
      start_time_ = ros::Time::now();
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {

      // use the method value() to extract the valid message.

      cmd_tools_.getSenders()->chassis_command_sender_->setMode(rm_msgs::ChassisCmd::RAW);
      cmd_tools_.getSenders()->chassis_command_sender_->getMsg()->command_source_frame = "base_link";
      ros::Time time = ros::Time::now();
      const double t = (time - start_time_).toSec();
      // const double vel_scale = slow_gyro_vel_scale *
      //   (1.5 + kGyroSinAmpRatio * std::sin(2 * M_PI * t / kGyroSinPeriod));
      double vel_scale = -slow_gyro_vel_scale_ * std::pow(std::abs(std::sin(2 * M_PI * t / kGyroSinPeriod)),5) + slow_gyro_bias_;
      cmd_tools_.getSenders()->vel_2d_command_sender_->setAngularZVel(vel_scale);
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true);
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      cmd_tools_.getSenders()->chassis_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
    }
  private:
    static constexpr double kGyroSinPeriod{3.0};

    tools::CmdTools & cmd_tools_;
    double slow_gyro_vel_scale_{};
    double slow_gyro_bias_{};
    ros::Time start_time_{};
  };

  class AbnormalStillStopAllMotion : public BT::SyncActionNode
  {
  public:
    AbnormalStillStopAllMotion(const std::string & name ,const BT::NodeConfig & config , tools::CmdTools & cmd_tools) : BT::SyncActionNode(name,config) , cmd_tools_(cmd_tools)
    {

    }

    BT::NodeStatus tick() override
    {
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
      cmd_tools_.getSenders()->chassis_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(ros::Time::now(),false);
      return BT::NodeStatus::SUCCESS;
    }
  private:
    tools::CmdTools & cmd_tools_;
  };

  class PatrolAbnormalBackHomeGoal : public BT::StatefulActionNode
  {
  public:
    PatrolAbnormalBackHomeGoal(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) ,navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      target_area_name = robot_color + "_center_sentry_patrol_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),2.0,false,false,false);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class PatrolAttackEnemyPositiveArea : public BT::StatefulActionNode
  {
  public:
    PatrolAttackEnemyPositiveArea(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard ,tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      if (robot_color == "red") //因为要打击的是对面的机器人，所以要把robot_color反相
      {
        robot_color = "blue";
      }else
      {
        robot_color = "red";
      }
      target_area_name = "attack_" + robot_color + "_positive_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class PatrolOwnOutpostArea : public BT::StatefulActionNode
  {
  public:
    PatrolOwnOutpostArea(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      target_area_name = robot_color + "_outpost_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class PatrolEnemyOutpostArea : public BT::StatefulActionNode
  {
  public:
    PatrolEnemyOutpostArea(const std::string & name ,const BT::NodeConfig & config ,tools::NavigationTools &navigation_tools) : StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color") };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=getInput<std::string>("robot_color").value();
      if (robot_color == "red") //因为要打击的是对面的机器人，所以要把robot_color反相
      {
        robot_color = "blue";
      }else
      {
        robot_color = "red";
      }
      target_area_name = robot_color + "_outpost_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),10.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class PatrolSentryPatrolArea : public BT::StatefulActionNode
  {
  public:
    PatrolSentryPatrolArea(const std::string & name ,const BT::NodeConfig & config , tools::NavigationTools &navigation_tools) : StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color") };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=getInput<std::string>("robot_color").value();
      target_area_name = robot_color + "_center_sentry_patrol_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoReturnBloodArea : public BT::StatefulActionNode
  {
  public:
    GotoReturnBloodArea(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools , tools::CmdTools &cmd_tools , tools::GimbalTools &gimbal_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools) , cmd_tools_(cmd_tools) , gimbal_tools_(gimbal_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<bool>("is_need_get_bullet"),
                  BT::InputPort<bool>("is_track_lock_gimbal")};
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      target_area_name = robot_color + "_supply_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      if (navigation_tools_.stepHoleCrossing())
      {
        return BT::NodeStatus::RUNNING;
      }
      cmd_tools_.getSenders()->base_pitch_command_sender_->setIsZipped(false);
      cmd_tools_.getSenders()->base_pitch_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.setZippedPitchHold(false, 0.0);
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        gimbal_tools_.yawSlowRoundStep();
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,false),2,false,true,true);
      ROS_INFO_THROTTLE(0.5,"GotoReturnBloodArea");
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
    tools::CmdTools &cmd_tools_;
    tools::GimbalTools &gimbal_tools_;
  };

  class PatrolHoleUpArea : public BT::StatefulActionNode
  {
  public:
    PatrolHoleUpArea(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      target_area_name = robot_color + "_hole_up_points";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoEnemyBaseArea : public BT::StatefulActionNode
  {
  public:
    GotoEnemyBaseArea(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      if (robot_color == "red") //因为要打击的是对面的机器人，所以要把robot_color反相
      {
        robot_color = "blue";
      }else
      {
        robot_color = "red";
      }
      target_area_name = robot_color + "_base_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,false),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoAttackEnemyEngineer : public BT::StatefulActionNode
  {
  public:
    GotoAttackEnemyEngineer(const std::string & name ,const BT::NodeConfig & config , BT::Blackboard & blackboard , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , blackboard_(blackboard) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      robot_color=blackboard_.get<std::string>("robot_color");
      if (robot_color == "red") //因为要打击的是对面的机器人，所以要把robot_color反相
      {
        robot_color = "blue";
      }else
      {
        robot_color = "red";
      }
      target_area_name ="wait_for_" + robot_color + "_engineer";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    BT::Blackboard &blackboard_;
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoConductPoint : public BT::StatefulActionNode
  {
  public:
    GotoConductPoint(const std::string & name ,const BT::NodeConfig & config , perception::Subscriber &subscriber , tools::NavigationTools &navigation_tools , tools::MiniMapTools &mini_map_tools) : BT::StatefulActionNode(name,config) ,subscriber_(subscriber) , navigation_tools_(navigation_tools) , mini_map_tools_(mini_map_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {  };
    }

    BT::NodeStatus onStart() override
    {
      target_pose_ = mini_map_tools_.getConductPoint();;
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(target_pose_,5,true,false,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelAllGoals();
      navigation_tools_.resetPatrolState();
    }

  private:
    geometry_msgs::PoseStamped target_pose_;
    perception::Subscriber & subscriber_;
    tools::NavigationTools &navigation_tools_;
    tools::MiniMapTools &mini_map_tools_;
  };

  class ChaseEnemy : public BT::StatefulActionNode
  {
  public:
    ChaseEnemy(const std::string & name ,const BT::NodeConfig & config , tools::NavigationTools &navigation_tools) : StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    BT::NodeStatus onStart() override
    {
      navigation_tools_.resetChaseState();
      return BT::NodeStatus::RUNNING;
    }

    static BT::PortsList providedPorts()
    {
      return {BT::InputPort<chase_policy::ChaseJudgeResult>("chase_judge_result")};
    }

    BT::NodeStatus onRunning() override
    {
      chase_policy::ChaseJudgeResult judge = chase_policy::ChaseJudgeResult::ALLOW;
      if (!getInput<chase_policy::ChaseJudgeResult>("chase_judge_result", judge))
      {
        ROS_WARN_THROTTLE(2.0, "[BT][chase] ChaseEnemy can not read chase_judge_result, fallback to ALLOW");
        judge = chase_policy::ChaseJudgeResult::ALLOW;
      }
      if (!navigation_tools_.chase(judge == chase_policy::ChaseJudgeResult::RESTRICTED)) // tf 转换或 SearchEnablePoint 服务失败：停止追击并成功退出
      {
        navigation_tools_.getMbfClient()->cancelGoal();
        navigation_tools_.resetLastTargetAtMap();
        return BT::NodeStatus::SUCCESS;
      }
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetLastTargetAtMap();
      navigation_tools_.resetChaseState();
    }

  private:
    tools::NavigationTools &navigation_tools_;
  };

  class SetChassisMode : public BT::SyncActionNode
  {
  public:
    SetChassisMode(const std::string &name ,const BT::NodeConfig &config) : SyncActionNode(name,config)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<int>("input_chassis_mode_id"),
                BT::OutputPort<int>("chassis_mode")};
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<int> input_chassis_mode_id = getInput<int>("input_chassis_mode_id");
      setOutput<int>("chassis_mode",input_chassis_mode_id.value());
      return BT::NodeStatus::SUCCESS;
    }

  private:

  };


  class SetIsEnableFight : public BT::SyncActionNode
  {
  public:
    SetIsEnableFight(const std::string &name ,const BT::NodeConfig &config , BT::Blackboard &blackboard) : SyncActionNode(name,config) , blackboard_(blackboard)
    {

    }

    static BT::PortsList providedPorts(){
      return { BT::InputPort<bool>("is_enable_fight") };
    }

    BT::NodeStatus tick() override
    {
      BT::Expected<bool> is_enable_fight = getInput<bool>("is_enable_fight");
      blackboard_.set<bool>("enable_fight",is_enable_fight.value());
      return BT::NodeStatus::SUCCESS;
    }
  private:
    BT::Blackboard &blackboard_;
  };

  class GetKeyboardCommand : public BT::SyncActionNode
  {
  public:
    GetKeyboardCommand(const std::string &name ,const BT::NodeConfig &config , perception::Subscriber &subscriber) : SyncActionNode(name , config) , subscriber_(subscriber)
    {

    }

    static BT::PortsList providedPorts()
    {
      return {BT::OutputPort<uint8_t>("keyboard_command")};
    }

    BT::NodeStatus tick() override
    {
      setOutput("keyboard_command",subscriber_.msgGetter<rm_msgs::ClientMapSendData>(perception::Subscriber::TopicId::CLIENT_MAP_SEND_DATA).message.command_keyboard);
      return BT::NodeStatus::SUCCESS;
    }
  private:
    perception::Subscriber &subscriber_;
  };

  class SetGyroInCombat : public BT::SyncActionNode
  {
  public:
    SetGyroInCombat(const std::string &name ,const BT::NodeConfig &config , tools::CmdTools &cmd_tools) : SyncActionNode(name , config) , cmd_tools_(cmd_tools)
    {

    }

    BT::PortsList providedPorts()
    {
      return {BT::InputPort<std::vector<double>>("standby_velocity")}; //TODO : 获取参数处未完成参数类型的适配
    }

    BT::NodeStatus tick() override
    {
      ros::Time time = ros::Time::now();
      std::vector<double> standby_velocity;
      getInput<std::vector<double>>("standby_velocity",standby_velocity);
      cmd_tools_.getSenders()->vel_2d_command_sender_->set2DVel(0.0, 0.0,
                                                standby_velocity[0] *
                                                        std::sin(ros::Time::now().toSec()) +
                                                    standby_velocity[1]);
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true);
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
      return BT::NodeStatus::SUCCESS;
    }
  private:
    tools::CmdTools &cmd_tools_;
  };

  class PatrolAttackArea : public BT::StatefulActionNode
  {
  public:
    PatrolAttackArea(const std::string & name ,const BT::NodeConfig & config  , tools::NavigationTools &navigation_tools , tools::CmdTools &cmd_tools , tools::GimbalTools &gimbal_tools) : BT::StatefulActionNode(name,config)  , navigation_tools_(navigation_tools), cmd_tools_(cmd_tools) , gimbal_tools_(gimbal_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<bool>("is_track_lock_gimbal"),
                    BT::InputPort<std::string>("robot_color")};
    }

    BT::NodeStatus onStart() override
    {
      std::string robot_color;
      getInput<std::string>("robot_color",robot_color);
      target_area_name = robot_color + "_attack_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      if (navigation_tools_.stepHoleCrossing())
      {
        return BT::NodeStatus::RUNNING;
      }
      cmd_tools_.getSenders()->base_pitch_command_sender_->setIsZipped(false);
      cmd_tools_.getSenders()->base_pitch_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.setZippedPitchHold(false, 0.0);
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        gimbal_tools_.yawSlowRoundStep();
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
    tools::CmdTools &cmd_tools_;
    tools::GimbalTools &gimbal_tools_;
  };

  class PatrolDefendArea : public BT::StatefulActionNode
  {
  public:
    PatrolDefendArea(const std::string & name ,const BT::NodeConfig & config  , tools::NavigationTools &navigation_tools , tools::CmdTools &cmd_tools , tools::GimbalTools &gimbal_tools) : BT::StatefulActionNode(name,config)  , navigation_tools_(navigation_tools), cmd_tools_(cmd_tools) , gimbal_tools_(gimbal_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<bool>("is_track_lock_gimbal"),
                    BT::InputPort<std::string>("robot_color")};
    }

    BT::NodeStatus onStart() override
    {
      std::string robot_color;
      getInput<std::string>("robot_color",robot_color);
      target_area_name = robot_color + "_defend_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      if (navigation_tools_.stepHoleCrossing())
      {
        return BT::NodeStatus::RUNNING;
      }
      cmd_tools_.getSenders()->base_pitch_command_sender_->setIsZipped(false);
      cmd_tools_.getSenders()->base_pitch_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.setZippedPitchHold(false, 0.0);
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        gimbal_tools_.yawSlowRoundStep();
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
    tools::CmdTools &cmd_tools_;
    tools::GimbalTools &gimbal_tools_;
  };

  class PatrolMiddleArea : public BT::StatefulActionNode
  {
  public:
    PatrolMiddleArea(const std::string & name ,const BT::NodeConfig & config  , tools::NavigationTools &navigation_tools , tools::CmdTools &cmd_tools , tools::GimbalTools &gimbal_tools) : BT::StatefulActionNode(name,config)  , navigation_tools_(navigation_tools), cmd_tools_(cmd_tools) , gimbal_tools_(gimbal_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<bool>("is_track_lock_gimbal") };
    }

    BT::NodeStatus onStart() override
    {
      target_area_name = "middle_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      if (navigation_tools_.stepHoleCrossing())
      {
        return BT::NodeStatus::RUNNING;
      }
      cmd_tools_.getSenders()->base_pitch_command_sender_->setIsZipped(false);
      cmd_tools_.getSenders()->base_pitch_command_sender_->sendCommand(ros::Time::now());
      cmd_tools_.setZippedPitchHold(false, 0.0);
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        gimbal_tools_.yawSlowRoundStep();
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,true),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
      bool track_lock = false;
      getInput<bool>("is_track_lock_gimbal", track_lock);
      if (!track_lock)
        cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
    tools::CmdTools &cmd_tools_;
    tools::GimbalTools &gimbal_tools_;
  };

  class GotoTrapezoidArea : public BT::StatefulActionNode
  {
  public:
    GotoTrapezoidArea(const std::string & name ,const BT::NodeConfig & config , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color") };
    }

    BT::NodeStatus onStart() override
    {
      robot_color = getInput<std::string>("robot_color").value();
      target_area_name = robot_color + "_trapezoid_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,false),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoBaseDefenceArea : public BT::StatefulActionNode
  {
  public:
    GotoBaseDefenceArea(const std::string & name ,const BT::NodeConfig & config , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color") };
    }

    BT::NodeStatus onStart() override
    {
      robot_color = getInput<std::string>("robot_color").value();
      target_area_name = robot_color + "_base_defence_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,false),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class GotoOwnFortress : public BT::StatefulActionNode
  {
  public:
    GotoOwnFortress(const std::string & name ,const BT::NodeConfig & config , tools::NavigationTools &navigation_tools) : BT::StatefulActionNode(name,config) , navigation_tools_(navigation_tools)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::string>("robot_color") };
    }

    BT::NodeStatus onStart() override
    {
      robot_color = getInput<std::string>("robot_color").value();
      target_area_name = robot_color + "_fortress_area";
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      navigation_tools_.patrol(navigation_tools_.getPatrolPoint(target_area_name,false),5.0,false,true,true);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
    }

  private:
    std::string robot_color;
    std::string target_area_name;
    tools::NavigationTools &navigation_tools_;
  };

  class AlignToRoadAreaYaw : public BT::StatefulActionNode
  {
  public:
    AlignToRoadAreaYaw(const std::string &name , const BT::NodeConfig &config , tools::CmdTools &cmd_tools , tools::NavigationTools &navigation_tools , perception::TfAccessor &tf_accessor) : StatefulActionNode(name , config) , cmd_tools_(cmd_tools) , navigation_tools_(navigation_tools) , tf_accessor_(tf_accessor)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::unordered_map<std::string, double>>("hole_line_yaws"),
                  BT::InputPort<double>("road_area_align_yaw_tolerance"),
                    BT::InputPort<double>("road_area_align_angular_vel"),
                      BT::InputPort<double>("road_area_align_timeout")};
    }

    BT::NodeStatus onStart() override
    {
      std::unordered_map<std::string, double> hole_line_yaws;
      if (!getInput<std::unordered_map<std::string, double>>("hole_line_yaws", hole_line_yaws))
      {
        ROS_ERROR("[BT] AlignToRoadAreaYaw can not read input [hole_line_yaws]");
        return BT::NodeStatus::FAILURE;
      }

      const geometry_msgs::TransformStamped cur_in_map = tf_accessor_.getTfTransform(
        perception::TfAccessor::FrameId::MAP, perception::TfAccessor::FrameId::BASE_LINK);
      geometry_msgs::Point cur;
      cur.x = cur_in_map.transform.translation.x;
      cur.y = cur_in_map.transform.translation.y;
      cur.z = cur_in_map.transform.translation.z;

      bool hole_area_matched = false;
      for (const auto& cur_area_name : navigation_tools_.determinePolygonsInWhich(cur))
      {
        const auto hole_line_yaw = hole_line_yaws.find(cur_area_name);
        if (hole_line_yaw != hole_line_yaws.end())
        {
          target_yaw_ = hole_line_yaw->second;
          hole_area_matched = true;
          break;
        }
      }
      if (!hole_area_matched)
      {
        ROS_WARN("[BT] AlignToRoadAreaYaw : current position matches no hole_line_yaw area, abort");
        return BT::NodeStatus::FAILURE;
      }

      align_start_time_ = ros::Time::now(); //记录本轮对准起始时刻，作为超时判定基准
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      ROS_INFO_THROTTLE(0.5,"AlignToRoadAreaYaw");
      const double current_yaw = yawFromQuat(tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,perception::TfAccessor::FrameId::BASE_LINK).transform.rotation);
      const double yaw_error = angles::shortest_angular_distance(current_yaw, target_yaw_);
      const ros::Time time = ros::Time::now();
      ROS_INFO_THROTTLE(1.0, "[BT] road area yaw aligned target=%.3f current=%.3f err=%.3f", target_yaw_,
                          current_yaw, yaw_error);

      if (std::fabs(yaw_error) <= getInput<double>("road_area_align_yaw_tolerance").value()) //已经旋转到指定角度的情况
      {
        cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
        cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time,true); //TODO : 需要测试参数应为true还是false，与功率限制有关
        cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
        ROS_INFO_THROTTLE(1.0, "[BT] road area yaw aligned target=%.3f current=%.3f err=%.3f", target_yaw_,
                          current_yaw, yaw_error);
        return BT::NodeStatus::SUCCESS;
      }

      // 防御：任何路径下第一次读 align_start_time_ 前先自愈（正常由 onStart 赋值）。
      if (align_start_time_.isZero())
        align_start_time_ = ros::Time::now();

      // 对准超时：超过 road_area_align_timeout 仍未到位，停转并上报失败。
      // if (ros::Time::now() - align_start_time_ > ros::Duration(getInput<double>("road_area_align_timeout").value()))
      // {
      //   navigation_tools_.getMbfClient()->cancelGoal();
      //   cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      //   cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true);
      //   cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
      //   ROS_WARN_THROTTLE(1.0, "[BT] road area yaw align timeout err=%.3f", yaw_error);
      //   return BT::NodeStatus::FAILURE;
      // }

      navigation_tools_.getMbfClient()->cancelGoal(); //没有旋转到指定角度的情况
      double angular_z = std::fabs(getInput<double>("road_area_align_angular_vel").value());
      if (angular_z < 0.2)
        angular_z = 0.2;
      angular_z = std::copysign(angular_z, yaw_error);
      cmd_tools_.getSenders()->vel_2d_command_sender_->set2DVel(0.0, 0.0, angular_z);
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, true);
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
      ROS_INFO_THROTTLE(0.5, "[BT] road area yaw aligning target=%.3f current=%.3f err=%.3f angular_z=%.3f",
                        target_yaw_, current_yaw, yaw_error, angular_z);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(ros::Time::now(), true);
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(ros::Time::now());
    }

  private:
    tools::CmdTools &cmd_tools_;
    tools::NavigationTools &navigation_tools_;
    perception::TfAccessor &tf_accessor_;
    ros::Time align_start_time_; //本轮对准起始时刻，超时判定基准
    double target_yaw_{0.0}; //onStart 时按当前所在区域从 hole_line_yaws 锁存的目标偏航角
  };

  class GotoAcrossHolePoint : public BT::StatefulActionNode
  {
  public:
    GotoAcrossHolePoint(const std::string &name ,const BT::NodeConfig &config , tools::NavigationTools &navigation_tools ,tools::CmdTools &cmd_tools , perception::TfAccessor &tf_accessor) : BT::StatefulActionNode(name,config) , navigation_tools_(navigation_tools) , cmd_tools_(cmd_tools) , tf_accessor_(tf_accessor)
    {

    }

    static BT::PortsList providedPorts()
    {
      return { BT::InputPort<std::unordered_map<std::string, std::pair<geometry_msgs::Point, geometry_msgs::Point>>>("hole_lines"),
                  BT::InputPort<std::string>("hole_name"), //洞口名字
                    BT::InputPort<bool>("is_forward_hole"), //正向过洞还是反向过洞
                      BT::InputPort<bool>("is_first_stage"), //过洞第一阶段还是第二阶段
                        BT::InputPort<std::string>("robot_color"), //机器人颜色
                            BT::OutputPort<bool>("is_across_hole")}; //代表是否正在过洞，由GotoAcrossHolePoint给出，在到达第一个过洞点，未到达第二个过洞点时为true
    }

    BT::NodeStatus onStart() override
    {
      goal_sent_ = false;
      std::unordered_map<std::string, std::pair<geometry_msgs::Point, geometry_msgs::Point>> hole_lines;
      std::string hole_name;
      std::string robot_color;
      bool is_forward_hole;
      bool is_first_stage;
      if (!getInput<std::unordered_map<std::string, std::pair<geometry_msgs::Point, geometry_msgs::Point>>>("hole_lines", hole_lines) ||
          !getInput<std::string>("hole_name", hole_name) ||
          !getInput<bool>("is_forward_hole", is_forward_hole) ||
          !getInput<bool>("is_first_stage", is_first_stage) ||
          !getInput<std::string>("robot_color", robot_color))
      {
        ROS_ERROR("[BT] GotoAcrossHolePoint can not read input");
        return BT::NodeStatus::FAILURE;
      }
      const auto hole_line = hole_lines.find(hole_name);
      if (hole_line == hole_lines.end())
      {
        ROS_ERROR("[BT] GotoAcrossHolePoint : hole [%s] is not in hole_lines", hole_name.c_str());
        return BT::NodeStatus::FAILURE;
      }

      const geometry_msgs::Point hole_point_red = hole_line->second.first;
      const geometry_msgs::Point hole_point_blue = hole_line->second.second;
      const bool own_is_blue = (robot_color == "blue");
      const geometry_msgs::Point own_side_point = own_is_blue ? hole_point_blue : hole_point_red;
      const geometry_msgs::Point enemy_side_point = own_is_blue ? hole_point_red : hole_point_blue;
      const geometry_msgs::Point target_point = is_forward_hole
        ? (is_first_stage ? own_side_point : enemy_side_point)
        : (is_first_stage ? enemy_side_point : own_side_point);

      const double hole_yaw = std::atan2(hole_point_blue.y - hole_point_red.y,
                                         hole_point_blue.x - hole_point_red.x);
      target_pose_.header.frame_id = "map";
      target_pose_.header.stamp = ros::Time::now();
      target_pose_.pose.position = target_point;
      tf2::Quaternion quaternion;
      quaternion.setRPY(0.0, 0.0, hole_yaw);
      target_pose_.pose.orientation = tf2::toMsg(quaternion);

      ROS_INFO("[BT] GotoAcrossHolePoint hole=%s forward=%d first_stage=%d target=(%.3f, %.3f)",
               hole_name.c_str(), static_cast<int>(is_forward_hole), static_cast<int>(is_first_stage),
               target_point.x, target_point.y);
      return onRunning();
    }

    BT::NodeStatus onRunning() override
    {
      bool is_first_stage;
      if (!getInput<bool>("is_first_stage",is_first_stage))
      {
        ROS_ERROR("[BT] GotoAcrossHolePoint can not read input [is_first_stage]");
        return BT::NodeStatus::FAILURE;
      }

      if (is_first_stage == false)
      {
        setOutput<bool>("is_across_hole",true);
      }

      geometry_msgs::TransformStamped cur_in_map;
      try
      {
        cur_in_map = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::MAP,
                                                 perception::TfAccessor::FrameId::BASE_LINK);
      }
      catch (tf2::TransformException& ex)
      {
        ROS_WARN("[BT] GotoAcrossHolePoint can not get current pose: %s", ex.what());
        return BT::NodeStatus::RUNNING;
      }

      const double distance_to_target =
        std::hypot(cur_in_map.transform.translation.x - target_pose_.pose.position.x,
                   cur_in_map.transform.translation.y - target_pose_.pose.position.y);
      const bool distance_reached = (distance_to_target < kReachTolerance);
      const bool mbf_reached = (navigation_tools_.getMbfClient()->getState() ==
                                actionlib::SimpleClientGoalState::SUCCEEDED);
      ROS_INFO("distance to target is %lf",distance_to_target);
      ROS_INFO("cur x is : %lf , cur y is : %lf , stamp_age = %.3f , frame = %s -> %s , stamp = %.3f",
               cur_in_map.transform.translation.x, cur_in_map.transform.translation.y,
               (ros::Time::now() - cur_in_map.header.stamp).toSec(), cur_in_map.header.frame_id.c_str(),
               cur_in_map.child_frame_id.c_str(), cur_in_map.header.stamp.toSec());
      ROS_INFO("tar x is : %lf , tar y is : %lf",target_pose_.pose.position.x,target_pose_.pose.position.y);
      if (distance_reached || mbf_reached)
      {
        navigation_tools_.getMbfClient()->cancelGoal();
        navigation_tools_.resetPatrolState();
        ROS_INFO("-------------------FIRST POINT SUCCESS----------------- distance=%.3f mbf_reached=%d",
                 distance_to_target, static_cast<int>(mbf_reached));

        if (is_first_stage == true)
        {
          setOutput<bool>("is_across_hole",true);
        }
        if (is_first_stage == false)
        {
          setOutput<bool>("is_across_hole",false);
        }
        return BT::NodeStatus::SUCCESS;
      }

      if (!goal_sent_)
      {
        ROS_INFO("goal_sent");
        navigation_tools_.resetPatrolState();
        navigation_tools_.patrol(target_pose_, 5.0, false, false, false);
        goal_sent_ = true;
        return BT::NodeStatus::RUNNING;
      }

      navigation_tools_.patrol(target_pose_, 5.0, false, false, false);

      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      navigation_tools_.resetPatrolState();
      cmd_tools_.getSenders()->base_pitch_command_sender_->setIsZipped(false);
      cmd_tools_.setZippedPitchHold(false, 0.0);
      setOutput<bool>("is_first_stage",true);
    }

  private:
    static constexpr double kReachTolerance{0.1};

    bool goal_sent_{false};
    tools::NavigationTools &navigation_tools_;
    geometry_msgs::PoseStamped target_pose_;
    tools::CmdTools &cmd_tools_;
    perception::TfAccessor &tf_accessor_;
  };

}

#endif //NEW_BEHAVIOR_TREE_CHASSIS_ACTION_NODE_H
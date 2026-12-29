//
// Created by root on 2026/3/15.
//

#ifndef NEW_BEHAVIOR_TREE_MANUAL_ACTION_NODE_H
#define NEW_BEHAVIOR_TREE_MANUAL_ACTION_NODE_H

#include <ros/ros.h>
#include "common/tools.h"
#include "perception_layer.h"
#include <behaviortree_cpp/action_node.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>

namespace manual
{
  class ManualSendChassisCmd : public BT::StatefulActionNode
  {
  public:
    ManualSendChassisCmd(const std::string &name , const BT::NodeConfig &config , tools::CmdTools &cmd_tools, tools::NavigationTools &navigation_tools , perception::Subscriber &subscriber , ros::NodeHandle &bt_nh) : StatefulActionNode(name , config) , cmd_tools_(cmd_tools), navigation_tools_(navigation_tools) , subscriber_(subscriber) , bt_nh_(bt_nh)
    {

    }

    BT::NodeStatus onStart() override
    {
      navigation_tools_.getMbfClient()->cancelGoal();
      ros::NodeHandle vel_nh(bt_nh_, "vel");
      if (!vel_nh.getParam("gyro_move_reduction", gyro_move_reduction_))
        ROS_ERROR("Gyro move reduction no defined (namespace: %s)", bt_nh_.getNamespace().c_str());
      if (!vel_nh.getParam("gyro_rotate_reduction", gyro_rotate_reduction_))
        ROS_ERROR("Gyro rotate reduction no defined (namespace: %s)", bt_nh_.getNamespace().c_str());
      vel_nh.getParam("still_gyro_vel", still_gyro_vel_);

      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      ros::Time time = ros::Time::now();
      const auto &dbus = subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message;
      const bool is_rotate = std::abs(dbus.ch_r_y) > 0.01 || std::abs(dbus.ch_r_x) > 0.01;
      bool is_gyro, is_gyro_move;

      if (std::abs(dbus.wheel) > 0.01)
      {
        cmd_tools_.getSenders()->chassis_command_sender_->setMode(rm_msgs::ChassisCmd::RAW);
        is_gyro = true;
        is_gyro_move = is_rotate;
      }
      else if (dbus.s_l == rm_msgs::DbusData::DOWN)
      {
        cmd_tools_.getSenders()->chassis_command_sender_->getMsg()->command_source_frame = "base_link";
        cmd_tools_.getSenders()->chassis_command_sender_->setMode(rm_msgs::ChassisCmd::RAW);
        is_gyro = false;
        is_gyro_move = false;
      }else
      {
        cmd_tools_.getSenders()->chassis_command_sender_->setFollowSourceFrame("yaw");
        cmd_tools_.getSenders()->chassis_command_sender_->getMsg()->command_source_frame = "yaw";
        cmd_tools_.getSenders()->chassis_command_sender_->setMode(rm_msgs::ChassisCmd::FOLLOW);
        is_gyro = false;
        is_gyro_move = false;
      }
      cmd_tools_.getSenders()->vel_2d_command_sender_->setAngularZVel(
        is_rotate ? dbus.wheel * gyro_rotate_reduction_ : dbus.wheel * still_gyro_vel_);
      if (dbus.s_l == rm_msgs::DbusData::DOWN)
      {
        cmd_tools_.getSenders()->vel_2d_command_sender_->setAngularZVel(-dbus.ch_l_x);
      }
      cmd_tools_.getSenders()->vel_2d_command_sender_->setLinearXVel(is_gyro
                                                     ? dbus.ch_r_y * gyro_move_reduction_
                                                     : dbus.ch_r_y);
      cmd_tools_.getSenders()->vel_2d_command_sender_->setLinearYVel(is_gyro
                                                     ? -dbus.ch_r_x * gyro_move_reduction_
                                                     : -dbus.ch_r_x);
      cmd_tools_.getSenders()->chassis_command_sender_->power_limit_->updateState(rm_common::PowerLimit::BURST);

      cmd_tools_.getSenders()->chassis_command_sender_->sendChassisCommand(time, is_gyro, is_gyro_move);
      cmd_tools_.getSenders()->vel_2d_command_sender_->sendCommand(time);
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      cmd_tools_.getSenders()->chassis_command_sender_->setZero();
      cmd_tools_.getSenders()->vel_2d_command_sender_->setZero();
    }

  private:
    tools::CmdTools &cmd_tools_;
    tools::NavigationTools &navigation_tools_;
    perception::Subscriber &subscriber_;
    ros::NodeHandle &bt_nh_;
    double gyro_move_reduction_{};
    double gyro_rotate_reduction_{};
    double still_gyro_vel_{};
  };

  class ManualSendGimbalCmd : public BT::StatefulActionNode
  {
  public:
    ManualSendGimbalCmd(const std::string &name , const BT::NodeConfig &config , tools::CmdTools &cmd_tools, perception::Subscriber &subscriber ,perception::TfAccessor &tf_accessor) : StatefulActionNode(name , config) , cmd_tools_(cmd_tools) , subscriber_(subscriber) ,tf_accessor_(tf_accessor)
    {

    }

    BT::NodeStatus onStart() override
    {
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      using frame = perception::TfAccessor::FrameId;
      if (subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.s_l == rm_msgs::DbusData::DOWN)
      {
        cmd_tools_.setRollZipped();
        return BT::NodeStatus::RUNNING;
      }
      if (cmd_tools_.getIsZipped() == true)
      {
        cmd_tools_.setRollUnzipped();
        return BT::NodeStatus::RUNNING;
      }
      geometry_msgs::TransformStamped pitch2yaw;
      try
      {
        pitch2yaw = tf_accessor_.getTfTransform(perception::TfAccessor::FrameId::YAW,perception::TfAccessor::FrameId::PITCH); //TODO:需要确认云台括扑
      }
      catch (tf2::TransformException& ex)
      {
        ROS_WARN_THROTTLE(0.5, "%s", ex.what());
      }

      ros::Time time = ros::Time::now();
      if (subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).message.id == 0 || subscriber_.msgGetter<rm_msgs::ShootCmd>(perception::Subscriber::TopicId::SHOOT_CMD).message.mode == rm_msgs::ShootCmd::STOP)
      {
        double scale_pitch = -subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.ch_l_y;
        cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::RATE);
        cmd_tools_.getSenders()->gimbal_command_sender_->setRate(-subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.ch_l_x, scale_pitch);
        if (cmd_tools_.getSenders()->gimbal_command_sender_->getMsg()->mode == rm_msgs::GimbalCmd::RATE)
          cmd_tools_.getSenders()->chassis_command_sender_->setFollowVelDes(
            cmd_tools_.getSenders()->gimbal_command_sender_->getMsg()->rate_yaw);
        else
          cmd_tools_.getSenders()->chassis_command_sender_->setFollowVelDes(0);
      }
      else
      {
        cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
        cmd_tools_.getSenders()->gimbal_command_sender_->setBulletSpeed(
          cmd_tools_.getSenders()->shooter_command_sender_->getSpeed());
      }
      cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
    }

  private:
    tools::CmdTools &cmd_tools_;
    perception::Subscriber &subscriber_;
    perception::TfAccessor &tf_accessor_;
  };

  class ManualSendShooterCmd : public BT::StatefulActionNode
  {
  public:
    ManualSendShooterCmd(const std::string &name ,const BT::NodeConfig &config , tools::CmdTools &cmd_tools, perception::Subscriber &subscriber) : StatefulActionNode(name , config) , cmd_tools_(cmd_tools) , subscriber_(subscriber)
    {

    }

    BT::NodeStatus onStart() override
    {
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      if (subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.s_l == rm_msgs::DbusData::UP)
      {
        if (ros::Time::now() - last_time_ > ros::Duration(0.5))
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setShootFrequency(rm_common::HeatLimit::LOW);
        }
        else
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setShootFrequency(rm_common::HeatLimit::MINIMAL);
        }
        cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::PUSH);
      }
      else
      {
        last_time_ = ros::Time::now();
        if (subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.s_l == rm_msgs::DbusData::MID)
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::READY);
        }
        else
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::STOP);
        }

      }

      cmd_tools_.getSenders()->shooter_command_sender_->checkError(ros::Time::now());
      cmd_tools_.getSenders()->shooter_command_sender_->sendCommand(ros::Time::now());
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      cmd_tools_.getSenders()->shooter_command_sender_->setZero();
    }

  private:
    tools::CmdTools &cmd_tools_;
    perception::Subscriber &subscriber_;
    ros::Time last_time_{};
  };

  class ManualTest : public BT::StatefulActionNode
  {
  public:
    ManualTest(const std::string &name, const BT::NodeConfig &config, tools::CmdTools &cmd_tools, perception::Subscriber &subscriber) : StatefulActionNode(name,config), cmd_tools_(cmd_tools), subscriber_(subscriber)
    {

    }

    BT::NodeStatus onStart() override
    {
      onRunning();
      return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override
    {
      using topic_id =  perception::Subscriber::TopicId;
      cmd_tools_.getSenders()->chassis_command_sender_->setZero();
      ros::Time time = ros::Time::now();
      if (cmd_tools_.getIsZipped() == true)
      {
        cmd_tools_.setRollUnzipped();
        return BT::NodeStatus::RUNNING;
      }
      if (subscriber_.msgGetter<rm_msgs::TrackData>(perception::Subscriber::TopicId::TRACK_DATA).message.id == 0 || subscriber_.msgGetter<rm_msgs::DbusData>(topic_id::DBUS_DATA).message.s_l == rm_msgs::DbusData::DOWN)
      {
        double scale_pitch = 0.0 , scale_yaw = 0.0;
        scale_pitch = -subscriber_.msgGetter<rm_msgs::DbusData>(topic_id::DBUS_DATA).message.ch_l_y;
        scale_yaw = -subscriber_.msgGetter<rm_msgs::DbusData>(topic_id::DBUS_DATA).message.ch_l_x;

        cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::RATE);
        cmd_tools_.getSenders()->gimbal_command_sender_->setRate(scale_yaw, scale_pitch);
      }
      else
      {
        cmd_tools_.getSenders()->gimbal_command_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
        cmd_tools_.getSenders()->gimbal_command_sender_->setBulletSpeed(
          cmd_tools_.getSenders()->shooter_command_sender_->getSpeed());
      }
      cmd_tools_.getSenders()->gimbal_command_sender_->sendCommand(ros::Time::now());

      if (subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.s_l == rm_msgs::DbusData::UP)
      {
        if (ros::Time::now() - last_time_ > ros::Duration(0.5))
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setShootFrequency(rm_common::HeatLimit::LOW);
        }
        else
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setShootFrequency(rm_common::HeatLimit::MINIMAL);
        }
        cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::PUSH);
      }
      else
      {
        last_time_ = ros::Time::now();
        if (subscriber_.msgGetter<rm_msgs::DbusData>(perception::Subscriber::TopicId::DBUS_DATA).message.s_l == rm_msgs::DbusData::MID)
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::READY);
        }
        else
        {
          cmd_tools_.getSenders()->shooter_command_sender_->setMode(rm_msgs::ShootCmd::STOP);
        }

      }
      cmd_tools_.getSenders()->shooter_command_sender_->checkError(ros::Time::now());
      ROS_INFO("send_command");
      cmd_tools_.getSenders()->shooter_command_sender_->sendCommand(ros::Time::now());
      return BT::NodeStatus::RUNNING;
    }

    void onHalted() override
    {
      cmd_tools_.getSenders()->gimbal_command_sender_->setZero();
      cmd_tools_.getSenders()->shooter_command_sender_->setZero();
    }

  private:
    tools::CmdTools &cmd_tools_;
    perception::Subscriber &subscriber_;
    ros::Time last_time_{};
  };
}

#endif //NEW_BEHAVIOR_TREE_MANUAL_ACTION_NODE_H
#pragma once

#include <string>
#include <vector>
#include <unordered_set>
#include <ros/ros.h>

namespace chase_policy
{
  enum ChaseJudgeResult
  {
    ALLOW,
    RESTRICTED,
    PROHIBITED
  };


  struct ChaseRestrictedZoneConfig
  {
    std::string name;
    bool is_target_area;
    int begin_time;
    int end_time;
  };

  struct ChaseGateInput
  {
    bool enabled{false}; // 追击总开关（配置项 enable_chase）

    std::unordered_set<std::string> target_area_names;
    std::unordered_set<std::string> staying_area_names;
    double present_game_time{0.0};
    bool ally_in_target_area{false}; // 敌方目标所在区域内有至少一个存活的我方机器人（Hero/工程/步兵，
    bool ally_in_middle_area{false}; // 我方有机器人占领了中央增益点
    // 需 HP>0 且位置落在同一区域）——追击需友军同区呼应
    bool target_attackable{false}; // 目标当前可攻击（在 target_fresh 基础上叠加场地硬禁/生命状态判定）
    bool line_of_sight_blocked{false}; // 目标->机器人直线是否被障碍挡住
  };

  struct ChaseGateDebug
  {
    const char* reason{""};
    std::string matched_zone;
  };

  /**@brief 根据传入的状态结构体，判断是否可以追击
   *@param chase_gate_input 状态结构体
   *@param restricted_zone_configs 限制追击区域配置
   *@return true为追，false为不追
   * **/
  [[nodiscard]] inline ChaseJudgeResult chaseGateAllows(const ChaseGateInput& chase_gate_input,
                                                        const std::vector<ChaseRestrictedZoneConfig>& restricted_zone_configs,
                                                        ChaseGateDebug* debug = nullptr)
  {
    const auto in_restriction_time_window = [](const double present_game_time, const ChaseRestrictedZoneConfig& config)
    {
      return present_game_time > config.begin_time && present_game_time < config.end_time;
    };

    bool target_area_allowed{true};
    std::string target_hit_zone;
    for (const auto& config : restricted_zone_configs)
    {
      if (config.is_target_area && chase_gate_input.target_area_names.count(config.name) != 0 &&
        in_restriction_time_window(chase_gate_input.present_game_time, config))
      {
        target_area_allowed = false;
        target_hit_zone = config.name;
        break;
      }
    }

    bool staying_area_allowed{true};
    std::string staying_hit_zone;
    for (const auto& config : restricted_zone_configs)
    {
      if (!config.is_target_area && chase_gate_input.staying_area_names.count(config.name) != 0 &&
        in_restriction_time_window(chase_gate_input.present_game_time, config))
      {
        staying_area_allowed = false;
        staying_hit_zone = config.name;
        break;
      }
    }

    const auto set_debug = [debug](const char* reason, const std::string& zone)
    {
      if (debug)
      {
        debug->reason = reason;
        debug->matched_zone = zone;
      }
    };

    if (!chase_gate_input.enabled)
    {
      set_debug("disabled", "");
      return PROHIBITED;
    }

    if (!chase_gate_input.target_attackable)
    {
      set_debug("target_not_attackable", "");
      return PROHIBITED;
    }
    // if (!chase_gate_input.ally_in_middle_area)
    // {
    //   set_debug("no_ally_in_middle", "");
    //   return PROHIBITED;
    // }

    if (chase_gate_input.line_of_sight_blocked)
    {
      set_debug("los_blocked", "");
      return PROHIBITED;
    }

    if (chase_gate_input.present_game_time < 60)
    {
      set_debug("present time < 60", "");
      return PROHIBITED;
    }

    if (!staying_area_allowed)
    {
      set_debug("staying_area_restricted", staying_hit_zone);
      return PROHIBITED;
    }
    if (!target_area_allowed)
    {
      set_debug("target_area_restricted", target_hit_zone);
      return RESTRICTED;
    }

    set_debug("allow", "");
    return ALLOW;
  }
} // namespace chase_policy

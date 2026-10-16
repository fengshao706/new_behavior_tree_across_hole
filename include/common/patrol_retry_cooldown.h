#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <ros/time.h>

namespace rm_behavior_tree
{

// Temporary navigation backoff keyed by both chassis mode and patrol area.
// A clock reset (common in bag replay) invalidates an entry instead of making
// it appear blocked until the old timestamp catches up.
class PatrolRetryCooldown
{
public:
  bool isCoolingDown(const int mode, const std::string& area, const ros::Time& now)
  {
    const auto it = find(mode, area);
    if (it == entries_.end() || now.isZero())
      return false;
    if (now < it->blocked_since || now >= it->blocked_until)
    {
      entries_.erase(it);
      return false;
    }
    return true;
  }

  bool start(const int mode, const std::string& area, const ros::Time& now, const double cooldown_sec)
  {
    if (area.empty() || now.isZero() || !std::isfinite(cooldown_sec) || cooldown_sec <= 0.0)
      return false;
    clear(mode, area);
    entries_.push_back({ mode, area, now, now + ros::Duration(cooldown_sec) });
    return true;
  }

  void clear(const int mode, const std::string& area)
  {
    entries_.erase(std::remove_if(entries_.begin(), entries_.end(), [&](const Entry& entry) {
                     return entry.mode == mode && entry.area == area;
                   }),
                   entries_.end());
  }

  void clearAll()
  {
    entries_.clear();
  }

private:
  struct Entry
  {
    int mode;
    std::string area;
    ros::Time blocked_since;
    ros::Time blocked_until;
  };

  std::vector<Entry>::iterator find(const int mode, const std::string& area)
  {
    return std::find_if(entries_.begin(), entries_.end(), [&](const Entry& entry) {
      return entry.mode == mode && entry.area == area;
    });
  }

  std::vector<Entry> entries_;
};

}  // namespace rm_behavior_tree

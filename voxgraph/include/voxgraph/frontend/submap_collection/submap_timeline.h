#pragma once

#include <algorithm>
#include <map>
#include <vector>

#include <cblox/core/common.h>
#include <rclcpp/rclcpp.hpp>

namespace voxgraph {
class SubmapTimeline {
 public:
  SubmapTimeline() = default;

  void addNextSubmap(const rclcpp::Time& submap_creation_timestamp,
                     const cblox::SubmapID& submap_id);

  bool lookupActiveSubmapByTime(const rclcpp::Time& timestamp,
                                cblox::SubmapID* submap_id) const;

  bool getPreviousSubmapId(cblox::SubmapID* submap_id) const;
  bool getFirstSubmapId(cblox::SubmapID* submap_id) const;
  bool getLastSubmapId(cblox::SubmapID* submap_id) const;

 private:
  // Map from each time interval's start time to the corresponding active submap
  std::map<const rclcpp::Time, cblox::SubmapID> submap_timeline_;
};
}  // namespace voxgraph

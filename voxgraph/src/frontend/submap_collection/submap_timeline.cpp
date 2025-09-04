#include "voxgraph/frontend/submap_collection/submap_timeline.h"

namespace voxgraph {
void voxgraph::SubmapTimeline::addNextSubmap(
    const rclcpp::Time& submap_creation_timestamp,
    const cblox::SubmapID& submap_id) {
  submap_timeline_.emplace_hint(submap_timeline_.end(),
                                submap_creation_timestamp, submap_id);
}

bool SubmapTimeline::lookupActiveSubmapByTime(
    const rclcpp::Time& timestamp, cblox::SubmapID* submap_id) const {
  CHECK_NOTNULL(submap_id);

  // Get an iterator to the end of the time interval in which timestamp falls
  auto iterator = submap_timeline_.upper_bound(timestamp);

  // Ensure that the timestamp does not fall after the last submap
  if (iterator == submap_timeline_.end()) {
    return false;
  }

  // The interval's active submap id is stored at its end point
  *submap_id = iterator->second;
  return true;
}

bool SubmapTimeline::getPreviousSubmapId(cblox::SubmapID* submap_id) const {
  CHECK_NOTNULL(submap_id);
  if (1 < submap_timeline_.size()) {
    *submap_id = (++submap_timeline_.crbegin())->second;
    return true;
  }
  return false;
}

bool SubmapTimeline::getFirstSubmapId(cblox::SubmapID* submap_id) const {
  CHECK_NOTNULL(submap_id);
  if (!submap_timeline_.empty()) {
    *submap_id = submap_timeline_.cbegin()->second;
    return true;
  }
  return false;
}

bool SubmapTimeline::getLastSubmapId(cblox::SubmapID* submap_id) const {
  CHECK_NOTNULL(submap_id);
  if (!submap_timeline_.empty()) {
    *submap_id = submap_timeline_.crbegin()->second;
    return true;
  }
  return false;
}
}  // namespace voxgraph

#pragma once

#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"

namespace voxgraph {
namespace io {
bool savePoseHistoryToFile(
    const std::string& filepath,
    const VoxgraphSubmapCollection::PoseStampedVector& pose_history) {
  // Write the pose history to a rosbag
  std::ofstream os;
  os.open(filepath, std::ios::out | std::ios::trunc);
  for (const geometry_msgs::msg::PoseStamped& pose_stamped : pose_history) {
    os << pose_stamped.header.stamp.sec << pose_stamped.pose.orientation.x;
  }
  os.close();
  return true;
}

template <typename T>
bool saveVectorToFile(const std::string& filepath, const std::vector<T> vec) {
  std::ofstream os;
  os.open(filepath, std::ios::out | std::ios::trunc);
  for (const auto& num : vec) {
    os << num << std::endl;
  }
  os.close();
  return true;
}
}  // namespace io
}  // namespace voxgraph

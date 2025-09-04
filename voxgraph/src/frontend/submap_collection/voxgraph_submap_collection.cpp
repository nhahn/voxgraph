#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"

#include <math.h>
#include <map>

#include <utility>

namespace voxgraph {
bool VoxgraphSubmapCollection::shouldCreateNewSubmap(
    const rclcpp::Time& current_time) {
  if (empty()) {
    RCLCPP_DEBUG(node_->get_logger(),
                  "Submap collection is empty. "
                  "Should create first submap.");
    return true;
  } else {
    // TODO(victorr): Add options to also consider distance traveled etc
    rclcpp::Time new_submap_creation_deadline =
        getActiveSubmap().getStartTime() + submap_creation_interval_;
    RCLCPP_DEBUG_STREAM(node_->get_logger(),
                         "Current time: " << current_time.seconds() << "\n"
                                          << "New creation submap deadline: "
                                          << new_submap_creation_deadline.seconds());
    return current_time > new_submap_creation_deadline;
  }
}

// Creates a gravity aligned new submap
SubmapID VoxgraphSubmapCollection::createNewSubmap(
    const Transformation& T_odom_base, const rclcpp::Time& submap_end_time,
    unsigned int robot_id) {

  // Define the new submap frame to be at the current robot pose
  // and have its Z-axis aligned with gravity
  Transformation T_odom__new_submap = T_odom_base; //gravityAlignPose(T_odom_base);

  SubmapID new_submap_id = robot_id << 16;
  if(getLastSubmapId(robot_id, &new_submap_id)) {
    new_submap_id += 1;
  }

  // Create the new submap
  cblox::SubmapCollection<VoxgraphSubmap>::createNewSubmap(
          T_odom__new_submap, new_submap_id);

  RCLCPP_DEBUG_STREAM(node_->get_logger(), "Created submap for robot: " << (new_submap_id >> 16) << " and id " << (new_submap_id & 0xFFFF) << " with pose\n"
                                     << T_odom__new_submap);

  // Add the new submap to the timeline
  multi_robot_submap_timeline_[robot_id].addNextSubmap(submap_end_time,
                                                         new_submap_id);
  return new_submap_id;
}

void VoxgraphSubmapCollection::addSubmapToTimeline(
    const VoxgraphSubmap& submap) {
  RCLCPP_INFO_STREAM(node_->get_logger(), "Created submap " << submap.getID() << " with pose\n"
                                    << submap.getPose());
  // Add the new submap to the timeline
  multi_robot_submap_timeline_[submap.getRobotID()].addNextSubmap(
      submap.getEndTime(), submap.getID());
}

bool VoxgraphSubmapCollection::getPreviousSubmapId(
    unsigned int robot_id, SubmapID* submap_id) const {
  const SubmapTimeline* submap_timeline_ptr =
      getSubmapTimelineForRobot(robot_id);
  return submap_timeline_ptr &&
         submap_timeline_ptr->getPreviousSubmapId(submap_id);
}

bool VoxgraphSubmapCollection::getFirstSubmapId(unsigned int robot_id,
                                                SubmapID* submap_id) const {
  const SubmapTimeline* submap_timeline_ptr =
      getSubmapTimelineForRobot(robot_id);
  return submap_timeline_ptr &&
         submap_timeline_ptr->getFirstSubmapId(submap_id);
}

bool VoxgraphSubmapCollection::getLastSubmapId(unsigned int robot_id,
                                               SubmapID* submap_id) const {
  const SubmapTimeline* submap_timeline_ptr =
      getSubmapTimelineForRobot(robot_id);
  return submap_timeline_ptr && submap_timeline_ptr->getLastSubmapId(submap_id);
}

bool VoxgraphSubmapCollection::getFirstSubmapId(SubmapID* submap_id) const {
  bool success = false;
  rclcpp::Time first_submap_start_time;
  for (const auto& robot_timeline : multi_robot_submap_timeline_) {
    SubmapID robot_first_submap_id;
    if (robot_timeline.second.getFirstSubmapId(&robot_first_submap_id)) {
      rclcpp::Time robot_first_submap_start_time =
          getSubmap(robot_first_submap_id).getStartTime();
      if (!success || robot_first_submap_start_time < first_submap_start_time) {
        first_submap_start_time = robot_first_submap_start_time;
        *submap_id = robot_first_submap_id;
        success = true;
      }
    }
  }
  return success;
}

bool VoxgraphSubmapCollection::getLastSubmapId(SubmapID* submap_id) const {
  bool success = false;
  rclcpp::Time last_submap_start_time;
  for (const auto& robot_timeline : multi_robot_submap_timeline_) {
    SubmapID robot_last_submap_id;
    if (robot_timeline.second.getLastSubmapId(&robot_last_submap_id)) {
      rclcpp::Time robot_last_submap_start_time =
          getSubmap(robot_last_submap_id).getStartTime();
      if (!success || last_submap_start_time < robot_last_submap_start_time) {
        last_submap_start_time = robot_last_submap_start_time;
        *submap_id = robot_last_submap_id;
        success = true;
      }
    }
  }
  return success;
}

bool VoxgraphSubmapCollection::lookupActiveSubmapByTime(
    const rclcpp::Time& timestamp, unsigned int robot_id,
    SubmapID* submap_id) {
  const SubmapTimeline* robot_submap_timeline_ptr =
      getSubmapTimelineForRobot(robot_id);
  if (robot_submap_timeline_ptr) {
    if (robot_submap_timeline_ptr->lookupActiveSubmapByTime(timestamp,
                                                            submap_id)) {
      return getSubmap(*submap_id).getStartTime() <= timestamp;
    }
  }
  return false;
}

VoxgraphSubmapCollection::PoseStampedVector
VoxgraphSubmapCollection::getPoseHistory() const {
  using PoseCountPair = std::pair<Transformation, int>;
  std::map<rclcpp::Time, PoseCountPair> averaged_trajectory;
  // Iterate over all submaps and poses
  for (const VoxgraphSubmap::ConstPtr& submap_ptr : getSubmapConstPtrs()) {
    for (const std::pair<const rclcpp::Time, Transformation>& time_pose_pair :
         submap_ptr->getPoseHistory()) {
      // Transform the pose from submap frame into odom frame
      const Transformation T_O_B_i =
          submap_ptr->getPose() * time_pose_pair.second;
      const rclcpp::Time& timestamp_i = time_pose_pair.first;

      // Insert, or average if there was a previous pose with the same stamp
      auto it = averaged_trajectory.find(timestamp_i);
      if (it == averaged_trajectory.end()) {
        averaged_trajectory.emplace(timestamp_i, PoseCountPair(T_O_B_i, 1));
      } else {
        it->second.second++;
        const double lambda = 1.0 / it->second.second;
        it->second.first = kindr::minimal::interpolateComponentwise(
            it->second.first, T_O_B_i, lambda);
      }
    }
  }

  // Copy the averaged trajectory poses into the msg and compute the total
  // trajectory length
  PoseStampedVector poses;
  float total_trajectory_length = 0.0;
  Transformation::Position previous_position;
  bool previous_position_initialized = false;
  for (const auto& kv : averaged_trajectory) {
    geometry_msgs::msg::PoseStamped pose_stamped_msg;
    pose_stamped_msg.header.stamp = kv.first;
    tf2::poseKindrToMsg(kv.second.first.cast<double>(), &pose_stamped_msg.pose);
    poses.emplace_back(pose_stamped_msg);

    if (previous_position_initialized) {
      total_trajectory_length +=
          (kv.second.first.getPosition() - previous_position).norm();
    } else {
      previous_position_initialized = true;
    }
    previous_position = kv.second.first.getPosition();
  }
  RCLCPP_INFO_STREAM(node_->get_logger(), "Total trajectory length: " << total_trajectory_length);
  return poses;
}


Transformation VoxgraphSubmapCollection::gravityAlignPose(
    const Transformation& input_pose) {
  // Use the logarithmic map to get the pose's [x, y, z, r, p, y] components
  Transformation::Vector6 T_vec = input_pose.log();

  // Print a warning if the original pitch & roll components were large
  constexpr float angle_threshold_rad = 30.f /* deg */ / 180.f * M_PI;
  if (std::abs(T_vec[3]) > angle_threshold_rad) {
     RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 
        1, "New submap creation called with proposed roll: "
               << T_vec[3]
               << "[rad]. This most likely isn't problematic, but keep in mind "
                  "that voxgraph only optimizes over XYZ and Yaw. So please "
                  "make sure that voxgraph's odometry input is in a coordinate "
                  "system whose Z-axis is roughly gravity aligned.");
  }
  if (std::abs(T_vec[4]) > angle_threshold_rad) {
     RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(),
        1, "New submap creation called with proposed pitch: "
               << T_vec[4]
               << "[rad]. This most likely isn't problematic, but keep in mind "
                  "that voxgraph only optimizes over XYZ and Yaw. So please "
                  "make sure that voxgraph's odometry input is in a coordinate "
                  "system whose Z-axis is roughly gravity aligned.");
  }

  // Set the roll and pitch to zero
  T_vec[3] = 0;
  T_vec[4] = 0;

  // Return the gravity aligned pose as a translation + quaternion,
  // using the exponential map
  return Transformation::exp(T_vec);
}

const SubmapTimeline* VoxgraphSubmapCollection::getSubmapTimelineForRobot(
    unsigned int robot_id) const {
  const auto submap_timeline_it = multi_robot_submap_timeline_.find(robot_id);
  if (submap_timeline_it != multi_robot_submap_timeline_.end()) {
    return &submap_timeline_it->second;
  } else {
    return nullptr;
  }
}
}  // namespace voxgraph

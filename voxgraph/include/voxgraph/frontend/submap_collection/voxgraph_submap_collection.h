#pragma once

#include <memory>
#include <utility>
#include <vector>

#include <cblox/core/common.h>
#include <cblox/core/submap_collection.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <minkindr_conversions/kindr_msg.h>
#include <rclcpp/rclcpp.hpp>
#include <voxblox/core/common.h>

#include "voxgraph/common.h"
#include "voxgraph/frontend/submap_collection/submap_timeline.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap.h"

namespace voxgraph {
class VoxgraphSubmapCollection
    : public cblox::SubmapCollection<VoxgraphSubmap> {
 public:
  typedef std::shared_ptr<VoxgraphSubmapCollection> Ptr;
  typedef std::shared_ptr<const VoxgraphSubmapCollection> ConstPtr;
  typedef std::vector<geometry_msgs::msg::PoseStamped> PoseStampedVector;

  explicit VoxgraphSubmapCollection(VoxgraphSubmap::Config submap_config,
                                    rclcpp::Node * node)
      : SubmapCollection(submap_config),
        node_(node),
        submap_creation_interval_(20, 0) {

        }

  void setSubmapCreationInterval(rclcpp::Duration submap_creation_interval) {
    submap_creation_interval_ = submap_creation_interval;
  }

  bool shouldCreateNewSubmap(const rclcpp::Time& current_time);

  // Overriden method that guarantees that the submap gets added to the timeline
  SubmapID createNewSubmap(const Transformation& T_odom_base,
                       const rclcpp::Time& submap_end_time,
                       unsigned int robot_id);

  // Delete the inherited methods to avoid accidental calls
  void createNewSubmap(const Transformation& T_O_S,
                       const SubmapID submap_id) = delete;
  SubmapID createNewSubmap(const Transformation& T_O_S) = delete;

  // void addSubmap(const VoxgraphSubmap& submap) override;
  // void addSubmap(VoxgraphSubmap&& submap) override;
  // void addSubmap(const typename VoxgraphSubmap::Ptr submap) override;
  void addSubmapToTimeline(const VoxgraphSubmap& submap);

  bool getPreviousSubmapId(unsigned int robot_id,
                           SubmapID* submap_id) const;
  bool getFirstSubmapId(unsigned int robot_id,
                        SubmapID* submap_id) const;
  bool getLastSubmapId(unsigned int robot_id,
                       SubmapID* submap_id) const;
  bool getFirstSubmapId(SubmapID* submap_id) const;
  bool getLastSubmapId(SubmapID* submap_id) const;

  bool lookupActiveSubmapByTime(const rclcpp::Time& timestamp,
                                unsigned int robot_id,
                                SubmapID* submap_id);

  PoseStampedVector getPoseHistory() const;

  // Create a gravity aligned poses, as used for the submap origins
  // NOTE: The submap origin poses must have zero pitch and roll since
  //       the pose graph optimization only operates in 4D (x, y, z and yaw).
 Transformation gravityAlignPose(const Transformation& input_pose);

 private:
  rclcpp::Node * node_;

  // Length of the time interval between the creation of subsequent submaps
  rclcpp::Duration submap_creation_interval_;  // In seconds

  // Timeline to enable lookups of submaps by time
  std::map<unsigned int, SubmapTimeline> multi_robot_submap_timeline_;
  const SubmapTimeline* getSubmapTimelineForRobot(
      unsigned int robot_id) const;
};
}  // namespace voxgraph

#pragma once

#include <string>

#include <cblox_msgs/msg/map_header.hpp>
#include <std_msgs/msg/header.hpp>

#include "voxgraph/common.h"
#include "voxgraph/frontend/frame_names.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"
#include <cblox_msgs/msg/map_layer.hpp>
#include <cblox_msgs/msg/map_pose_updates.hpp>
#include "voxgraph_msgs/msg/map_surface.hpp"

namespace voxgraph {
class SubmapServer {
 public:
  explicit SubmapServer(rclcpp::Node * node, FrameNames frame_names);

  // Publish maps using the publishers that are members of this server instance
  void publishSubmap(const VoxgraphSubmap& submap, const rclcpp::Time& timestamp);
  void publishSubmapTsdf(const VoxgraphSubmap& submap,
                         const rclcpp::Time& timestamp);
  void publishSubmapTsdfAndEsdf(const VoxgraphSubmap& submap,
                                const rclcpp::Time& timestamp);
  void publishSubmapSurfacePointcloud(const VoxgraphSubmap& submap,
                                      const rclcpp::Time& timestamp);
  void publishSubmapPoses(
      const VoxgraphSubmapCollection::Ptr& submap_collection_ptr,
      const rclcpp::Time& timestamp);
  void publishActiveSubmap(
      const VoxgraphSubmapCollection::Ptr& submap_collection_ptr,
      const rclcpp::Time& current_timestamp);

  // "Bring your own publisher" methods
  // NOTE: These methods are provided s.t. they can be called using publishers
  //       to custom topics and without requiring a SubmapServer instance.
  //       They are therefore static.
  static void publishSubmapTsdf(const VoxgraphSubmap& submap,
                                const std::string& frame_id,
                                const rclcpp::Time& timestamp,
                                rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr submap_tsdf_publisher);
  static void publishSubmapTsdfAndEsdf(
      const VoxgraphSubmap& submap, const std::string& frame_id,
      const rclcpp::Time& timestamp, rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr submap_esdf_publisher);
  static void publishSubmapSurfacePointcloud(
      const VoxgraphSubmap& submap, const std::string& frame_id,
      const rclcpp::Time& timestamp,
      rclcpp::Publisher<voxgraph_msgs::msg::MapSurface>::SharedPtr submap_surface_pointcloud_publisher);
  static void publishSubmapPoses(
      const VoxgraphSubmapCollection::Ptr& submap_collection_ptr,
      const std::string& frame_id, const rclcpp::Time& timestamp,
      rclcpp::Publisher<cblox_msgs::msg::MapPoseUpdates>::SharedPtr submap_poses_publisher);

 private:
  rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr submap_tsdf_pub_;
  rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr submap_esdf_pub_;
  rclcpp::Publisher<voxgraph_msgs::msg::MapSurface>::SharedPtr submap_surface_pointcloud_pub_;
  rclcpp::Publisher<cblox_msgs::msg::MapPoseUpdates>::SharedPtr submap_poses_pub_;

  static constexpr bool fake_6dof_transforms_ = true;

  FrameNames frame_names_;

  // Conversion method from Kindr transforms to Eigen Affine3f transforms
  static void transformKindrToEigen(const Transformation& kindr,
                                    Eigen::Affine3f* eigen) {
    CHECK_NOTNULL(eigen);
    *eigen =
        Eigen::Translation3f(kindr.getPosition()) * kindr.getEigenQuaternion();
  }
};
}  // namespace voxgraph
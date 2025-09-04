#pragma once

#include <memory>
#include <string>

#include <cblox/core/submap_collection.h>
#include <cblox/mesh/submap_mesher.h>
#include <minkindr_conversions/kindr_msg.h>
#include <minkindr_conversions/kindr_tf.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <voxblox_ros/mesh_vis.h>

#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"

namespace voxgraph {
class SubmapVisuals {
 public:
  explicit SubmapVisuals(VoxgraphSubmap::Config submap_config,
                         voxblox::MeshIntegratorConfig mesh_config);

  void setMeshOpacity(float mesh_opacity) { mesh_opacity_ = mesh_opacity; }

  void publishMesh(const voxblox::MeshLayer::Ptr& mesh_layer_ptr,
                   const std::string& submap_frame,
                   rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher,
                   const voxblox::ColorMode& color_mode =
                       voxblox::ColorMode::kLambertColor) const;

  void publishMesh(
      const cblox::SubmapCollection<VoxgraphSubmap>& submap_collection,
      const cblox::SubmapID& submap_id, const voxblox::Color& submap_color,
      const std::string& submap_frame, rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher) const;

  void publishSeparatedMesh(
      const cblox::SubmapCollection<VoxgraphSubmap>& submap_collection,
      const std::string& mission_frame, rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher);

  void publishCombinedMesh(
      const cblox::SubmapCollection<VoxgraphSubmap>& submap_collection,
      const std::string& mission_frame, rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher);

  void saveSeparatedMesh(
      const std::string& filepath,
      const cblox::SubmapCollection<VoxgraphSubmap>& submap_collection);

  void saveCombinedMesh(
      const std::string& filepath,
      const cblox::SubmapCollection<VoxgraphSubmap>& submap_collection);

  void publishBox(const BoxCornerMatrix& box_corner_matrix,
                  const voxblox::Color& box_color, const std::string& frame_id,
                  const std::string& name_space,
                  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher) const;

  void publishPoseHistory(const VoxgraphSubmapCollection& submap_collection,
                          const std::string& mission_frame, const rclcpp::Time& stamp,
                          rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher) const;

 private:
  voxblox::MeshIntegratorConfig mesh_config_;
  std::unique_ptr<cblox::SubmapMesher> separated_submap_mesher_;
  std::unique_ptr<cblox::SubmapMesher> combined_submap_mesher_;

  float mesh_opacity_;
};
}  // namespace voxgraph

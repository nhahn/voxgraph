#include "voxgraph/frontend/voxgraph_mapper.h"

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <minkindr_conversions/kindr_msg.h>
#include <minkindr_conversions/kindr_xml.h>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "voxgraph/frontend/submap_collection/submap_timeline.h"
#include "voxgraph/tools/io.h"
#include "voxgraph/tools/ros_params.h"
using namespace std::chrono_literals;

namespace voxgraph {

VoxgraphMapper::VoxgraphMapper(rclcpp::Node * node)
    : VoxgraphMapper(node,
                     getVoxgraphSubmapConfigFromRosParams(node),
                     voxblox::getMeshIntegratorConfigFromRosParam(node)) {
}

VoxgraphMapper::VoxgraphMapper(rclcpp::Node * node,
                               VoxgraphSubmap::Config submap_config,
                               voxblox::MeshIntegratorConfig mesh_config)
    : node_(node),
      verbose_(false),
      submap_config_(submap_config),
      submap_collection_ptr_(
      std::make_shared<VoxgraphSubmapCollection>(submap_config_, node)),
      frame_names_(FrameNames::fromRosParams(node)),
      submap_vis_(submap_config_, mesh_config),
      projected_map_server_(node),
      pointcloud_integrator_(node),
      submap_server_(node, frame_names_)
       {
  // Setup interaction with ROS
  RCLCPP_DEBUG(node->get_logger(), "Setting up voxgraph");
  getParametersFromRos();
  advertiseTopics();
  advertiseServices();
}

void VoxgraphMapper::getParametersFromRos() {

  // Get the mesh visualization interval
  double update_mesh_every_n_sec = 0.0;
  update_mesh_every_n_sec = node_->declare_parameter("voxblox.update_mesh_every_n_sec", update_mesh_every_n_sec);

  if (update_mesh_every_n_sec > 0.0) {
    update_mesh_timer_ = node_->create_wall_timer(
        std::chrono::duration<double>(update_mesh_every_n_sec),
        std::bind(&VoxgraphMapper::publishActiveSubmapMeshCallback, this));
  }
  float mesh_opacity = 1.0;
  mesh_opacity = node_->declare_parameter("voxblox.mesh_opacity", mesh_opacity);
  submap_vis_.setMeshOpacity(mesh_opacity);
  // Read TSDF integrator params from their sub-namespace
  pointcloud_integrator_.setTsdfIntegratorConfigFromRosParam(node_);
}

void VoxgraphMapper::advertiseTopics() {
  separated_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "separated_mesh", 3);
  active_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "active_mesh", 3);
  combined_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "combined_mesh", 3);
  pose_history_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      "pose_history", 3);
}

void VoxgraphMapper::advertiseServices() {
  publish_separated_mesh_srv_ = node_->create_service<std_srvs::srv::Empty>("publish_separated_mesh", 
    std::bind(&VoxgraphMapper::publishSeparatedMeshCallback, this, std::placeholders::_1, std::placeholders::_2)); 
  publish_combined_mesh_srv_ = node_->create_service<std_srvs::srv::Empty>("publish_combined_mesh", 
    std::bind(&VoxgraphMapper::publishCombinedMeshCallback, this, std::placeholders::_1, std::placeholders::_2));

  save_to_file_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("save_to_file", 
      std::bind(&VoxgraphMapper::saveToFileCallback, this, std::placeholders::_1, std::placeholders::_2));
  save_pose_history_to_file_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("save_pose_history_to_file", 
      std::bind(&VoxgraphMapper::savePoseHistoryToFileCallback, this, std::placeholders::_1, std::placeholders::_2));
  save_separated_mesh_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("save_separated_mesh", 
      std::bind(&VoxgraphMapper::saveSeparatedMeshCallback, this, std::placeholders::_1, std::placeholders::_2));
  save_combined_mesh_srv_ = node_->create_service<voxblox_msgs::srv::FilePath>("save_combined_mesh", 
      std::bind(&VoxgraphMapper::saveCombinedMeshCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void VoxgraphMapper::updateSubmapPoses(const PoseMap& pose_map, const rclcpp::Time& current_timestamp) {
  for (const auto& [key, value] : pose_map) {
    submap_collection_ptr_->setSubmapPose(key, kindr::minimal::QuatTransformationTemplate(value));
  }
  publishMaps(current_timestamp);
}

template <typename PCLPoint>
void VoxgraphMapper::integratePointCloud(SubmapID submap_id, 
                          const typename pcl::PointCloud<PCLPoint>::Ptr pcl_cloud, const rclcpp::Time& current_timestamp,
                          const voxblox::Transformation& T_submap_offset) {

    // Integrate the pointcloud
    pointcloud_integrator_.integratePointcloud<PCLPoint>(
        pcl_cloud, T_submap_offset,
        submap_collection_ptr_->getActiveSubmapPtr().get());
    // Add the current pose to the submap's pose history
    submap_collection_ptr_->getActiveSubmapPtr()->addPoseToHistory(
        current_timestamp, T_submap_offset);

    // Publish the pose history
    if (pose_history_pub_->get_subscription_count() > 0) {
      submap_vis_.publishPoseHistory(
          *submap_collection_ptr_,
          frame_names_.output_odom_frame, current_timestamp, pose_history_pub_);
    }

}
template void VoxgraphMapper::integratePointCloud<pcl::PointXYZRGB>(SubmapID submap_id, 
                          const pcl::PointCloud<pcl::PointXYZRGB>::Ptr pcl_cloud, const rclcpp::Time& current_timestamp,
                          const voxblox::Transformation& T_submap_offset);
template void VoxgraphMapper::integratePointCloud<pcl::PointXYZ>(SubmapID submap_id, 
                          const pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud, const rclcpp::Time& current_timestamp,
                          const voxblox::Transformation& T_submap_offset);
template void VoxgraphMapper::integratePointCloud<pcl::PointXYZI>(SubmapID submap_id, 
                          const pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_cloud, const rclcpp::Time& current_timestamp,
                          const voxblox::Transformation& T_submap_offset);

SubmapID VoxgraphMapper::switchToNewSubmap(unsigned int robot_id, const Transformation& rootPose, const rclcpp::Time& current_timestamp) {

  if (!submap_collection_ptr_->empty()) {
    submap_collection_ptr_->getActiveSubmapPtr()->finishSubmap();
    publishActiveSubmapMeshCallback();
    submap_server_.publishSubmap(
      submap_collection_ptr_->getSubmap(submap_collection_ptr_->getActiveSubmapID()),
      current_timestamp);
  }
                              RCLCPP_DEBUG(node_->get_logger(), "Creating a new submap");
  // Create the new submap
  return submap_collection_ptr_->createNewSubmap(rootPose, current_timestamp, robot_id);
}

void VoxgraphMapper::publishActiveSubmapMeshCallback() {
  if (!submap_collection_ptr_->exists(
          submap_collection_ptr_->getActiveSubmapID())) {
    RCLCPP_WARN(node_->get_logger(), "[VoxgraphMapper] Active submap does not exist!");
    return;
  }

  // publish active mesh
  if (active_mesh_pub_->get_subscription_count() > 0) {
    cblox::SubmapID active_submap_id =
        submap_collection_ptr_->getActiveSubmapID();
    submap_vis_.publishMesh(
        *submap_collection_ptr_, active_submap_id,
        voxblox::rainbowColorMap(
            static_cast<double>(active_submap_id) /
            static_cast<double>(cblox::kDefaultColorCycleLength)),
        frame_names_.output_active_submap_frame,
        active_mesh_pub_);
  }
}

bool VoxgraphMapper::publishSeparatedMeshCallback(
    [[maybe_unused]] std_srvs::srv::Empty::Request::SharedPtr request, 
    [[maybe_unused]] std_srvs::srv::Empty::Response::SharedPtr response) {
  submap_vis_.publishSeparatedMesh(
      *submap_collection_ptr_,
      frame_names_.output_odom_frame, separated_mesh_pub_);
  return true;  // Tell ROS it succeeded
}

bool VoxgraphMapper::publishCombinedMeshCallback(
    [[maybe_unused]] std_srvs::srv::Empty::Request::SharedPtr request, 
    [[maybe_unused]] std_srvs::srv::Empty::Response::SharedPtr response) {
  submap_vis_.publishCombinedMesh(
      *submap_collection_ptr_,
      frame_names_.output_odom_frame, combined_mesh_pub_);
  return true;  // Tell ROS it succeeded
}

// bool VoxgraphMapper::finishMapCallback(std_srvs::Empty::Request& request,
//                                        std_srvs::Empty::Response& response) {
//   // Indicate that the previous submap is finished
//   // s.t. its cached members are generated
//   if (!submap_collection_ptr_->empty()) {
//     ROS_INFO("Finishing the last submap");
//     submap_collection_ptr_->getActiveSubmapPtr()->finishSubmap();
//   }

//   // Add registration constraints for all overlapping submaps
//   if (registration_constraints_enabled_) {
//     ROS_INFO(
//         "Updating the registration constraints "
//         "to include the last submap");
//     pose_graph_interface_.updateRegistrationConstraints();
//   }

//   // Optimize the pose graph
//   optimizePoseGraph();

//   // Publishing the finished submap
//   submap_server_.publishActiveSubmap(submap_collection_ptr_, rclcpp::Time::now());
//   publishMaps(rclcpp::Time::now());

//   ROS_INFO("The map is now finished and ready to be saved");
//   return true;
// }

bool VoxgraphMapper::saveToFileCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response) {
  submap_collection_ptr_->saveToFile(request->file_path);
  return true;
}

bool VoxgraphMapper::savePoseHistoryToFileCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response) {
  RCLCPP_INFO_STREAM(node_->get_logger(), "Writing pose history to bag at: " << request->file_path);
  io::savePoseHistoryToFile(request->file_path,
                            submap_collection_ptr_->getPoseHistory());
  return true;
}

bool VoxgraphMapper::saveSeparatedMeshCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response) {
  submap_vis_.saveSeparatedMesh(request->file_path, *submap_collection_ptr_);
  return true;  // Tell ROS it succeeded
}

bool VoxgraphMapper::saveCombinedMeshCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    [[maybe_unused]] voxblox_msgs::srv::FilePath::Response::SharedPtr response) {
  submap_vis_.saveCombinedMesh(request->file_path, *submap_collection_ptr_);
  return true;  // Tell ROS it succeeded
}

void VoxgraphMapper::publishMaps(const rclcpp::Time& current_timestamp) {
  // Publish the meshes if there are subscribers
  // NOTE: Users can request new meshes at any time through service calls
  //       so there's no point in publishing them just in case
  
  //Only publish a new batch if we've finished publishing the last batch
  if ((!combined_publisher_future.valid() || combined_publisher_future.wait_for(10ms) == std::future_status::ready) 
        && combined_mesh_pub_->get_subscription_count() > 0) {
      if (combined_publisher_future.valid()) {
        combined_publisher_future.get();
      }
      combined_publisher_future = std::async(&SubmapVisuals::publishCombinedMesh, &submap_vis_, 
        *submap_collection_ptr_, frame_names_.output_odom_frame, combined_mesh_pub_);
  }

  //Only publish a new batch if we've finished publishing the last batch
  if ((!separate_publisher_future.valid() || separate_publisher_future.wait_for(10ms) == std::future_status::ready) 
        && separated_mesh_pub_->get_subscription_count() > 0) {
      if (separate_publisher_future.valid()) {
        separate_publisher_future.get();
      }
      separate_publisher_future = std::async(
        &SubmapVisuals::publishSeparatedMesh, &submap_vis_,
        *submap_collection_ptr_,
        frame_names_.output_odom_frame, separated_mesh_pub_);
  }
  // Publish the submap collection
  projected_map_server_.publishProjectedMap(*submap_collection_ptr_,
                                            current_timestamp, frame_names_.output_odom_frame);

  // Publish the submap poses
  submap_server_.publishSubmapPoses(submap_collection_ptr_, current_timestamp);

  // Publish the loop closure edges
}
}  // namespace voxgraph

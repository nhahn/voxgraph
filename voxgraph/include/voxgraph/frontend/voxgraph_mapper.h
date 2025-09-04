#pragma once

#include <future>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/empty.hpp>
#include <voxblox_msgs/srv/file_path.hpp>

#include "voxgraph/common.h"
#include "voxgraph/frontend/frame_names.h"
#include "voxgraph/frontend/measurement_processors/gps_processor.h"
#include "voxgraph/frontend/measurement_processors/pointcloud_integrator.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"
#include "voxgraph/tools/data_servers/projected_map_server.h"
#include "voxgraph/tools/data_servers/submap_server.h"
#include "voxgraph/tools/visualization/submap_visuals.h"

#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace voxgraph {
class VoxgraphMapper {
 public:
  // Constructor & Destructor
  typedef std::map<SubmapID, Eigen::Matrix4f> PoseMap;
  VoxgraphMapper(rclcpp::Node * node);
  VoxgraphMapper(rclcpp::Node * node,
                 VoxgraphSubmap::Config submap_config,
                 voxblox::MeshIntegratorConfig mesh_config);
  ~VoxgraphMapper() = default;

  // ROS topic callbacks
  template <typename PCLPoint>
  void integratePointCloud(SubmapID submap_id, 
                           const typename pcl::PointCloud<PCLPoint>::Ptr pcl_cloud, const rclcpp::Time& current_timestamp,
                           const voxblox::Transformation& T_submap_offset);
  SubmapID switchToNewSubmap(unsigned int robot_id, const Transformation& rootPose, const rclcpp::Time& current_timestamp);
  void updateSubmapPoses(const PoseMap& pose_map, const rclcpp::Time& current_timestamp);

  // ROS timer callbacks
  void publishActiveSubmapMeshCallback();

  // ROS service callbacks
  bool publishSeparatedMeshCallback(
      std_srvs::srv::Empty::Request::SharedPtr request,     // NOLINT
      std_srvs::srv::Empty::Response::SharedPtr response);  // NOLINT
  bool publishCombinedMeshCallback(
      std_srvs::srv::Empty::Request::SharedPtr request,                            // NOLINT
      std_srvs::srv::Empty::Response::SharedPtr response);                         // NOLINT

  bool saveToFileCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT
  bool savePoseHistoryToFileCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT
  bool saveSeparatedMeshCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT
  bool saveCombinedMeshCallback(
    voxblox_msgs::srv::FilePath::Request::SharedPtr request,
    voxblox_msgs::srv::FilePath::Response::SharedPtr response);  // NOLINT

  const VoxgraphSubmapCollection& getSubmapCollection() {
    return *submap_collection_ptr_;
  }

 private:
  // Node handles
  rclcpp::Node * node_;

  // Verbosity and debug mode
  bool verbose_;

  // Flag and helper to automatically pause rosbags during graph optimization
  // NOTE: This is useful when playing bags faster than real-time or when
  //       experimenting with optimization settings

  // Interaction with ROS
  void advertiseTopics();
  void advertiseServices();
  void getParametersFromRos();

  // New submap creation, pose graph optimization and map publishing
  void publishMaps(const rclcpp::Time& current_timestamp);

//   // ROS topic subscribers
//   std::string pointcloud_topic_;
//   int subscriber_queue_length_;
//   ros::Subscriber pointcloud_subscriber_;
//   // TODO(victorr): Add support for absolute pose measurements

  // Timers.
  rclcpp::TimerBase::SharedPtr update_mesh_timer_;

  // ROS topic publishers
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr separated_mesh_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr active_mesh_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr combined_mesh_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pose_history_pub_;

  // ROS service servers
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr publish_separated_mesh_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr publish_combined_mesh_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr save_to_file_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr save_pose_history_to_file_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr save_separated_mesh_srv_;
  rclcpp::Service<voxblox_msgs::srv::FilePath>::SharedPtr save_combined_mesh_srv_;
  // TODO(victorr): Add srvs to receive absolute pose and loop closure updates

  // Instantiate the submap collection
  VoxgraphSubmap::Config submap_config_;
  VoxgraphSubmapCollection::Ptr submap_collection_ptr_;

  std::future<void> combined_publisher_future;
  std::future<void> separate_publisher_future;

  FrameNames frame_names_;

  // Visualization tools
  SubmapVisuals submap_vis_;

  ProjectedMapServer projected_map_server_;

  // Measurement processors
  PointcloudIntegrator pointcloud_integrator_;

  SubmapServer submap_server_;

  // Map servers, used to share the projected map and submaps with ROS nodes
};
}  // namespace voxgraph

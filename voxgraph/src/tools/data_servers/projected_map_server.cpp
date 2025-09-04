#include "voxgraph/tools/data_servers/projected_map_server.h"

#include <cblox_msgs/msg/map_layer.hpp>
#include <voxblox_ros/conversions.h>
#include <voxblox_ros/ptcloud_vis.h>
#include <pcl_conversions/pcl_conversions.h>

namespace voxgraph {
ProjectedMapServer::ProjectedMapServer(rclcpp::Node * node) {
  RCLCPP_DEBUG(node->get_logger(), "Setting up voxgraph projected map server");
  projected_tsdf_map_pub_ = node->create_publisher<cblox_msgs::msg::MapLayer>("projected_map_tsdf", 1);
  projected_pointcloud_pub_ =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("surface_pointcloud", 1);
}

void ProjectedMapServer::publishProjectedMap(
    const voxgraph::VoxgraphSubmapCollection& submap_collection,
    const rclcpp::Time& timestamp, const std::string& frame) {
  // Only publish if there are subscribers
  if (projected_tsdf_map_pub_->get_subscription_count() > 0) {
    publishProjectedMap(submap_collection, timestamp, frame, projected_tsdf_map_pub_);
  }
  if (projected_pointcloud_pub_->get_subscription_count() > 0) {
    publishProjectedPC(submap_collection, timestamp, frame, projected_pointcloud_pub_);
  }
}

void ProjectedMapServer::publishProjectedPC(
      const VoxgraphSubmapCollection& submap_collection,
      const rclcpp::Time& timestamp, const std::string& frame,
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr projected_pc_publisher)
{
    // Create a pointcloud with distance = intensity.
  pcl::PointCloud<pcl::PointXYZRGB> pointcloud;
  auto map = submap_collection.getProjectedMap();
  const float surface_distance_thresh = map->voxel_size() * 0.75;
  voxblox::createSurfacePointcloudFromTsdfLayer(map->getTsdfLayer(),surface_distance_thresh, &pointcloud);

  // createPointcloudFromTsdfLayer(tsdf_map_->getTsdfLayer(), &pointcloud);
  pointcloud.header.frame_id = frame;

  auto pointcloud_message = std::make_unique<sensor_msgs::msg::PointCloud2>() ;
  pcl::toROSMsg(pointcloud, *pointcloud_message);
  projected_pc_publisher->publish(std::move(pointcloud_message));
}

void ProjectedMapServer::publishProjectedMap(
      const VoxgraphSubmapCollection& submap_collection,
      const rclcpp::Time& timestamp, const std::string& frame,
      rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr projected_map_publisher) {
  // Create the message and set its headers
  auto projected_map_tsdf_msg = std::make_unique<cblox_msgs::msg::MapLayer>();
  projected_map_tsdf_msg->header = generateHeaderMsg(timestamp, frame);
  projected_map_tsdf_msg->map_header = generateMapHeaderMsg(submap_collection, frame);

  // Set the message's TSDF
  voxblox::serializeLayerAsMsg<voxblox::TsdfVoxel>(
      submap_collection.getProjectedMap()->getTsdfLayer(), false,
      &projected_map_tsdf_msg->tsdf_layer);
  projected_map_tsdf_msg->tsdf_layer.action =
      static_cast<uint8_t>(voxblox::MapDerializationAction::kReset);

  // Publish
  projected_map_publisher->publish(std::move(projected_map_tsdf_msg));
}

std_msgs::msg::Header ProjectedMapServer::generateHeaderMsg(
    const rclcpp::Time& timestamp, const std::string& frame) {
  std_msgs::msg::Header msg_header;
  // TODO(victorr): Get the world frame name from FrameNames once implemented
  msg_header.frame_id = frame;
  msg_header.stamp = timestamp;
  return msg_header;
}

cblox_msgs::msg::MapHeader ProjectedMapServer::generateMapHeaderMsg(
    const VoxgraphSubmapCollection& submap_collection, const std::string& frame) {
  // Set the map ID and type
  cblox_msgs::msg::MapHeader map_header;
  map_header.id = 0;
  map_header.is_submap = false;

  SubmapID first;
  SubmapID last;
  // Set the map's start and end time
  if (!submap_collection.empty() && submap_collection.getFirstSubmapId(&first) && submap_collection.getFirstSubmapId(&last)) {
    map_header.start_time =
        submap_collection.getSubmap(first)
            .getStartTime();
    map_header.end_time =
        submap_collection.getSubmap(last)
            .getEndTime();
  } else {
    map_header.start_time = rclcpp::Time(0);
    map_header.end_time = rclcpp::Time(0);
  }

  // Set the pose estimate to zero
  // TODO(victorr): Get the world frame name from FrameNames once implemented
  map_header.pose_estimate.frame_id = frame;
  tf2::poseKindrToMsg(Transformation().cast<double>(),
                     &map_header.pose_estimate.map_pose);

  return map_header;
}
}  // namespace voxgraph

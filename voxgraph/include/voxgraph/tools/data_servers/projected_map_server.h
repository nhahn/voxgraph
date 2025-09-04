#pragma once

#include <cblox_msgs/msg/map_header.hpp>
#include <cblox_msgs/msg/map_layer.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "voxgraph/common.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"

namespace voxgraph {
class ProjectedMapServer {
 public:
  explicit ProjectedMapServer(rclcpp::Node * node);

  // Publish the map using this map server instance's ros publisher member
  void publishProjectedMap(const VoxgraphSubmapCollection& submap_collection,
                           const rclcpp::Time& timestamp, const std::string& frame);

  // "Bring your own publisher" method
  // NOTE: This method is provided s.t. it can be called using publishers to
  //       custom topics and without requiring a ProjectedMapServer instance.
  //       It is therefore static.
  static void publishProjectedMap(
      const VoxgraphSubmapCollection& submap_collection,
      const rclcpp::Time& timestamp, const std::string& frame,
      rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr projected_map_publisher);

 static void publishProjectedPC(
      const VoxgraphSubmapCollection& submap_collection,
      const rclcpp::Time& timestamp, const std::string& frame,
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr projected_pc_publisher);

 private:
  rclcpp::Publisher<cblox_msgs::msg::MapLayer>::SharedPtr projected_tsdf_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      projected_pointcloud_pub_;

  // Convenience methods to generate the message and submap headers
  static std_msgs::msg::Header generateHeaderMsg(const rclcpp::Time& timestamp, const std::string& frame);
  static cblox_msgs::msg::MapHeader generateMapHeaderMsg(
      const VoxgraphSubmapCollection& submap_collection,
      const std::string& frame);
};
}  // namespace voxgraph
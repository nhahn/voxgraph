#pragma once

#include <memory>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <voxblox/integrator/tsdf_integrator.h>
#include <voxblox/utils/color_maps.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>

#include "voxgraph/common.h"
#include "voxgraph/frontend/submap_collection/voxgraph_submap_collection.h"

namespace voxgraph {
class PointcloudIntegrator {
 public:
  explicit PointcloudIntegrator(rclcpp::Node * node, bool verbose = false);

  void setTsdfIntegratorConfigFromRosParam(rclcpp::Node * node);

  void integratePointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr pointcloud_msg,
                           const voxblox::Transformation& T_submap_sensor,
                           VoxgraphSubmap* submap_ptr);

template <typename PCLPoint>
  void integratePointcloud(const typename pcl::PointCloud<PCLPoint>::Ptr pcl_cloud,
                           const voxblox::Transformation& T_submap_sensor,
                           VoxgraphSubmap* submap_ptr);

  void integratePointcloud(const voxblox::Pointcloud& pointcloud,
                           const voxblox::Colors& colors,
                           const voxblox::Transformation& T_submap_sensor,
                           VoxgraphSubmap* submap_ptr);


 private:
  bool verbose_;
  rclcpp::Node * node_;
  // Tools used when integrating the pointclouds into submaps
  std::shared_ptr<voxblox::ColorMap> color_map_;
  voxblox::TsdfIntegratorBase::Config tsdf_integrator_config_;
  std::unique_ptr<voxblox::FastTsdfIntegrator> tsdf_integrator_;
};
}  // namespace voxgraph

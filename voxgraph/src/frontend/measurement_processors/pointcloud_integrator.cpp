#include "voxgraph/frontend/measurement_processors/pointcloud_integrator.h"

#include <string>
#include <utility>

#include <pcl_conversions/pcl_conversions.h>
#include <voxblox_ros/conversions.h>
#include <voxblox_ros/ros_parameters.hpp>

namespace voxgraph {
PointcloudIntegrator::PointcloudIntegrator( rclcpp::Node * node, bool verbose)
    : verbose_(verbose), color_map_(new voxblox::GrayscaleColorMap()), node_(node) {
  // Configure the color map
  color_map_->setMaxValue(10000.0);
}

void PointcloudIntegrator::setTsdfIntegratorConfigFromRosParam(
    rclcpp::Node * node) {
  tsdf_integrator_config_ =
      voxblox::getTsdfIntegratorConfigFromRosParam(node);
}

template <typename PCLPoint>
void PointcloudIntegrator::integratePointcloud(const typename pcl::PointCloud<PCLPoint>::Ptr pcl_cloud,
                                              const voxblox::Transformation& T_submap_sensor,
                                                VoxgraphSubmap* submap_ptr) {
      voxblox::Pointcloud pointcloud;
      voxblox::Colors colors;
      voxblox::convertPointcloud(*pcl_cloud, color_map_, &pointcloud, &colors);
      integratePointcloud(pointcloud, colors, T_submap_sensor, submap_ptr);

  }
template void PointcloudIntegrator::integratePointcloud<pcl::PointXYZRGB>(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr pcl_cloud,
                                              const voxblox::Transformation& T_submap_sensor,
                                                VoxgraphSubmap* submap_ptr);
template void PointcloudIntegrator::integratePointcloud<pcl::PointXYZ>(const pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud,
                                              const voxblox::Transformation& T_submap_sensor,
                                                VoxgraphSubmap* submap_ptr);
template void PointcloudIntegrator::integratePointcloud<pcl::PointXYZI>(const pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_cloud,
                                              const voxblox::Transformation& T_submap_sensor,
                                                VoxgraphSubmap* submap_ptr);                                                

void PointcloudIntegrator::integratePointcloud(const voxblox::Pointcloud& pointcloud,
                          const voxblox::Colors& colors,
                          const voxblox::Transformation& T_submap_sensor,
                          VoxgraphSubmap* submap_ptr) {

  // Initialize the TSDF integrator if this has not yet been done
  if (!tsdf_integrator_) {
    tsdf_integrator_.reset(new voxblox::FastTsdfIntegrator(
        tsdf_integrator_config_,
        submap_ptr->getTsdfMapPtr()->getTsdfLayerPtr()));
    RCLCPP_INFO(node_->get_logger(), "Initialized TSDF Integrator");
  }
  voxblox::Traversability traversability_values; 
  // TODO(victorr): Implement optional Cartographer style simultaneous
  //                integration into multiple submaps for guaranteed overlap

  // Point the integrator to the current submap
  tsdf_integrator_->setLayer(submap_ptr->getTsdfMapPtr()->getTsdfLayerPtr());

  // Integrate the pointcloud (and report timings if requested)
  RCLCPP_DEBUG(node_->get_logger(), "Integrating a pointcloud with %lu points.",
                pointcloud.size());
  auto start = node_->now();
  tsdf_integrator_->integratePointCloud(T_submap_sensor, pointcloud, colors, traversability_values);
  auto end = node_->now();
  RCLCPP_DEBUG(node_->get_logger(),
      "Finished integrating in %f seconds, submap %u now has %lu blocks.",
      (end - start).seconds(), submap_ptr->getID(),
      submap_ptr->getTsdfMap().getTsdfLayer().getNumberOfAllocatedBlocks());
}

void PointcloudIntegrator::integratePointcloud(
    const sensor_msgs::msg::PointCloud2::SharedPtr pointcloud_msg,
    const voxblox::Transformation& T_submap_sensor,
    VoxgraphSubmap* submap_ptr) {
  CHECK_NOTNULL(submap_ptr);

  // Convert the pointcloud msg into a voxblox::Pointcloud
  voxblox::Pointcloud pointcloud;
  voxblox::Colors colors;
  // Detect the PCL pointcloud type
  bool color_pointcloud = false;
  bool has_intensity = false;
  for (size_t d = 0; d < pointcloud_msg->fields.size(); ++d) {
    if (pointcloud_msg->fields[d].name == std::string("rgb")) {
      color_pointcloud = true;
      // Quick hack to fix PCL color parsing
      pointcloud_msg->fields[d].datatype = sensor_msgs::msg::PointField::FLOAT32;
    } else if (pointcloud_msg->fields[d].name == std::string("intensity")) {
      has_intensity = true;
    }
  }
  // Convert differently depending on RGB or I type
  if (color_pointcloud) {
    pcl::PointCloud<pcl::PointXYZRGB> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(*pointcloud_msg, pointcloud_pcl);
    voxblox::convertPointcloud(pointcloud_pcl, color_map_, &pointcloud,
                               &colors);
  } else if (has_intensity) {
    pcl::PointCloud<pcl::PointXYZI> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(*pointcloud_msg, pointcloud_pcl);
    voxblox::convertPointcloud(pointcloud_pcl, color_map_, &pointcloud,
                               &colors);
  } else {
    pcl::PointCloud<pcl::PointXYZ> pointcloud_pcl;
    // pointcloud_pcl is modified below:
    pcl::fromROSMsg(*pointcloud_msg, pointcloud_pcl);
    voxblox::convertPointcloud(pointcloud_pcl, color_map_, &pointcloud,
                               &colors);
  }
  integratePointcloud(pointcloud, colors, T_submap_sensor, submap_ptr);
}
}  // namespace voxgraph

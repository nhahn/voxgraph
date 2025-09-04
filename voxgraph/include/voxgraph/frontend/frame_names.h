#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>

namespace voxgraph {
struct FrameNames {
  // Coordinate frame naming convention
  //   - M: Mission (for a single run of a single robot this corresponds to the
  //   World frame)
  //   - O: Odometry input frame
  //   - B: Base link (often corresponds to the robot's IMU frame)
  //   - C: Sensor frame of the pointcloud sensor
  //   - S: Active submap (used by the PointcloudIntegrator and MapTracker)
  //  The full transform input and output chains are O -> B and M -> S -> B -> C
  //  respectively, where:
  //   - T_O_B is provided by the odometry input
  //   - T_M_S corresponds the the optimized pose of the active submap
  //   - T_S_B corresponds to the pose of the robot in the current submap
  //   - T_B_C stores the transform from the pointcloud sensor
  //           to the base_link frame

  // Input frame names
  std::string tf_prefix = "";
  std::string input_odom_frame = "odom";
  std::string input_base_link_frame = "base_link";
  // NOTE: When 'use_tf_transforms' is set to True, the sensor_frame must also
  //       be defined. But we do not do this in this class since it is already
  //       given in the header.frame_id field of the PointCloud2 msgs.

  // Output frame names
  std::string output_odom_frame = "local_map";
  std::string output_active_submap_frame = "active_submap";
  std::string output_sensor_frame = "voxgraph_sensor";

  // Static method to parse ROS params
  static FrameNames fromRosParams(rclcpp::Node * node) {

    FrameNames frame_names;
    // Inputs
    node->get_parameter("tf_prefix", frame_names.tf_prefix);
    node->get_parameter("frontend.odom_frame", frame_names.input_odom_frame);
    node->get_parameter("frontend.base_frame", frame_names.input_base_link_frame);

    frame_names.output_odom_frame = frame_names.tf_prefix + frame_names.output_odom_frame;
    frame_names.output_active_submap_frame = frame_names.tf_prefix + frame_names.output_active_submap_frame;

    frame_names.input_odom_frame = node->declare_parameter("voxblox.input_odom_frame", frame_names.input_odom_frame);
    frame_names.input_base_link_frame = node->declare_parameter("voxblox.input_base_link_frame", frame_names.input_base_link_frame);
    //Outputs
    frame_names.output_odom_frame = node->declare_parameter("voxblox.output_odom_frame", frame_names.output_odom_frame);
    frame_names.output_active_submap_frame = node->declare_parameter("voxblox.output_active_submap_frame", frame_names.output_active_submap_frame);
    RCLCPP_DEBUG(node->get_logger(), "configured frame names");
    return frame_names;
  }
};
}  // namespace voxgraph
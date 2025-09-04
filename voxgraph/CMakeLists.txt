cmake_minimum_required(VERSION 3.15)
project(voxgraph)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()
set(AMENT_ENABLE_TESTING 0)
set(CMAKE_MACOSX_RPATH 0)

# Load necessary ROS 2 packages
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(Protobuf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(glog REQUIRED)

ament_auto_find_build_dependencies()

#############
# LIBRARIES #
#############
# NOTE: The library is static to avoid segfaults that
#       otherwise occur in voxblox multi threading

ament_auto_add_library(${PROJECT_NAME} SHARED
    src/frontend/voxgraph_mapper.cpp
    src/frontend/measurement_processors/pointcloud_integrator.cpp
    src/frontend/submap_collection/bounding_box.cpp
    src/frontend/submap_collection/submap_timeline.cpp
    src/frontend/submap_collection/voxgraph_submap.cpp
    src/frontend/submap_collection/voxgraph_submap_collection.cpp
    src/tools/data_servers/projected_map_server.cpp
    src/tools/data_servers/submap_server.cpp
    src/tools/visualization/submap_visuals.cpp
)


##########
# EXPORT #
##########

ament_auto_package()

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

cmake_minimum_required(VERSION 3.5)
project(voxgraph_msgs)

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# message generation
rosidl_generate_interfaces(
    ${PROJECT_NAME}
        "msg/LoopClosure.msg"
        "msg/LoopClosureEdge.msg"
        "msg/LoopClosureEdgeList.msg"
        "msg/MapSurface.msg"
    DEPENDENCIES 
        std_msgs 
        geometry_msgs
        sensor_msgs
        cblox_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

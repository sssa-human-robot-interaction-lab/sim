cmake_minimum_required(VERSION 3.8)
project(sim)

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)

add_compile_definitions(NDEBUG)

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

find_package(urdf REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(kdl_parser REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_setup_srdf_plugins REQUIRED)
find_package(moveit_setup_framework REQUIRED)

find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)

find_package(Eigen3 REQUIRED)

find_library(CUDA cuda)

include_directories(
  include
  /usr/include/physx
  /usr/include/pvdruntime
)

add_library(${PROJECT_NAME}_api
  src/sim_api.cpp
)

ament_target_dependencies(${PROJECT_NAME}_api
  rclcpp
  ament_index_cpp

  urdf
  tf2_ros
  kdl_parser

  geometry_msgs
  sensor_msgs

  moveit_core
  moveit_ros_planning
  moveit_setup_srdf_plugins
  moveit_setup_framework

  Eigen3
)

target_link_libraries(${PROJECT_NAME}_api 
  assimp
  gsl
  /usr/lib/physx/libPhysXExtensions_static_64.a
  /usr/lib/physx/libPhysX_static_64.a
  /usr/lib/physx/libPhysXPvdSDK_static_64.a
  /usr/lib/physx/libPhysXCharacterKinematic_static_64.a
  /usr/lib/physx/libPhysXCooking_static_64.a
  /usr/lib/physx/libPhysXCommon_static_64.a
  /usr/lib/physx/libPhysXFoundation_static_64.a
  /usr/lib/physx/libPVDRuntime_64.so
  libPhysXGpu_64.so
)

add_library(${PROJECT_NAME}_hw_controller SHARED
  src/sim_hw_controller.cpp
)
ament_target_dependencies(${PROJECT_NAME}_hw_controller
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  hardware_interface
  controller_interface
)

target_link_libraries(${PROJECT_NAME}_hw_controller ${PROJECT_NAME}_api)

if(DEFINED ENV{ENABLE_TF})
  string(TOLOWER "$ENV{ENABLE_TF}" ENABLE_TF_LOWER)
  if(ENABLE_TF_LOWER STREQUAL "true" OR ENABLE_TF_LOWER STREQUAL "1" OR ENABLE_TF_LOWER STREQUAL "on")
    set(ENABLE_TF_SUBGROUPS ON)
  else()
    set(ENABLE_TF_SUBGROUPS OFF)
  endif()
else()
  # default if not defined
  set(ENABLE_TF_SUBGROUPS OFF)
endif()

message(STATUS "ENABLE_TF from environment: $ENV{ENABLE_TF}")
message(STATUS "TF_SUBGROUPS resolved to: ${ENABLE_TF_SUBGROUPS}")

if(ENABLE_TF_SUBGROUPS)
  message(STATUS "TF_SUBGROUPS enabled")
  target_compile_definitions(${PROJECT_NAME}_api PUBLIC TF_SUBGROUPS=1)
else()
  message(STATUS "TF_SUBGROUPS disabled")
  target_compile_definitions(${PROJECT_NAME}_api PUBLIC TF_SUBGROUPS=0)
endif()

pluginlib_export_plugin_description_file(controller_interface sim_hw_controller_plugin.xml)

install(TARGETS 
  ${PROJECT_NAME}_api
  ${PROJECT_NAME}_hw_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_package()


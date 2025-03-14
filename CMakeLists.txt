cmake_minimum_required(VERSION 3.8)
project(sim)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)

add_compile_definitions(NDEBUG)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(urdf REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_setup_srdf_plugins REQUIRED)
find_package(moveit_setup_framework REQUIRED)

find_library(CUDA cuda)

include_directories(
  include
  /usr/include/physx
  /usr/include/pvdruntime
  /usr/include/eigen3
)

# Rest of libraries setup
set(${PROJECT_NAME}_LIBRARIES 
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
)

if (CUDA STREQUAL "CUDA-NOTFOUND")
  message(WARNING "CUDA not found, skipping CUDA libraries")
else()
  message("CUDA found, adding CUDA libraries")
  set(${PROJECT_NAME}_LIBRARIES "${${PROJECT_NAME}_LIBRARIES};libPhysXGpu_64.so;libcuda.so")
endif()

add_library(${PROJECT_NAME}_api
  src/sim_api.cpp
)

ament_target_dependencies(${PROJECT_NAME}_api
  rclcpp
  ament_index_cpp
  Eigen3
  urdf
  geometry_msgs
  sensor_msgs
  kdl_parser
  tf2_ros
  moveit_core
  moveit_ros_planning
  moveit_setup_srdf_plugins
)

target_link_libraries(${PROJECT_NAME}_api
  ${${PROJECT_NAME}_LIBRARIES}
)

add_library(${PROJECT_NAME}_hw_controller SHARED
  src/sim_hw_controller.cpp
)
ament_target_dependencies(${PROJECT_NAME}_hw_controller
  rclcpp
  hardware_interface
  controller_interface
)
target_link_libraries(${PROJECT_NAME}_hw_controller ${PROJECT_NAME}_api)

pluginlib_export_plugin_description_file(controller_interface sim_hw_controller_plugin.xml)

install(TARGETS 
  ${PROJECT_NAME}_api
  ${PROJECT_NAME}_hw_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()


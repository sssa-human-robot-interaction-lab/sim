cmake_minimum_required(VERSION 3.8)
project(sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)
set(PX_BUILD_TYPE checked)

if (PX_BUILD_TYPE STREQUAL "debug" OR PX_BUILD_TYPE STREQUAL "checked" OR PX_BUILD_TYPE STREQUAL "release" OR PX_BUILD_TYPE STREQUAL "profile")
  message("Building with PX_BUILD_TYPE=${PX_BUILD_TYPE}")
else()
  message(FATAL_ERROR "PX_BUILD_TYPE must be one of debug, checked, or release")
endif()

add_compile_definitions(NDEBUG)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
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
find_package(ASSIMP REQUIRED)
find_package(GSL REQUIRED)

include_directories(
  include
  physx
  pvdruntime
)

# Rest of libraries setup
set(${PROJECT_NAME}_LIBRARIES 
  ${ASSIMP_LIBRARIES}
  ${GSL_LIBRARIES}
  libPhysXExtensions_static_64.a
  libPhysX_static_64.a
  libPhysXPvdSDK_static_64.a
  libPhysXCharacterKinematic_static_64.a
  libPhysXCooking_static_64.a
  libPhysXCommon_static_64.a
  libPhysXFoundation_static_64.a
  libPVDRuntime_64.so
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
  geometry_msgs
  sensor_msgs
)

add_executable(${PROJECT_NAME}_node src/sim_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_api)

add_library(${PROJECT_NAME}_hw_controller
  src/sim_hw_controller.cpp
)
ament_target_dependencies(${PROJECT_NAME}_hw_controller
  rclcpp
  hardware_interface
  controller_interface
)
target_link_libraries(${PROJECT_NAME}_hw_controller ${PROJECT_NAME}_api)

install(TARGETS 
  ${PROJECT_NAME}_api
  ${PROJECT_NAME}_node
  ${PROJECT_NAME}_hw_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()


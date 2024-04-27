cmake_minimum_required(VERSION 3.0.2)
project(sim)

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)
set(PX_BUILD_TYPE release) 

if (PX_BUILD_TYPE STREQUAL "debug" OR PX_BUILD_TYPE STREQUAL "checked" OR PX_BUILD_TYPE STREQUAL "release")
else()
  message(FATAL_ERROR "PX_BUILD_TYPE must be one of debug, checked, or release")
endif()

include(source/acados_ocp/cmake/acados_ocpConfig.cmake)

add_compile_definitions(NDEBUG)

find_package(catkin REQUIRED
  roscpp
  controller_interface
  kdl_parser
  tf
  geometry_msgs
  sensor_msgs
  interactive_markers
  srdfdom
  dynamic_reconfigure
  pluginlib
  combined_robot_hw
  controller_manager
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_setup_assistant
)

find_package(VTK REQUIRED)
find_package(ASSIMP REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/SimControl.cfg
  cfg/SimGrasp.cfg
  cfg/SimThrows.cfg
)

include_directories(
  source
  ${catkin_INCLUDE_DIRS}
  $ENV{PX_ROOT_DIR}/include
  ${VTK_INCLUDE_DIRS}
  ${acados_ocp_INCLUDE_DIRS}
  )

add_executable(${PROJECT_NAME}_combined_hw_interface src/${PROJECT_NAME}_combined_hw_interface.cpp)
  
target_link_libraries(${PROJECT_NAME}_combined_hw_interface ${catkin_LIBRARIES})

set(${PROJECT_NAME}_LIBRARIES 
  ${catkin_LIBRARIES} 
  ${acados_ocp_LIBRARIES}
  ${VTK_LIBRARIES}
  ${ASSIMP_LIBRARIES}
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXExtensions_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysX_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXPvdSDK_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCharacterKinematic_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCooking_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCommon_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXFoundation_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXGpu_64.so
)

if (PX_BUILD_TYPE STREQUAL "debug" OR PX_BUILD_TYPE STREQUAL "checked")
  set(${PROJECT_NAME}_LIBRARIES "${${PROJECT_NAME}_LIBRARIES};cuda")
endif()

add_executable(${PROJECT_NAME}_node src/sim_node.cpp)

target_link_libraries(${PROJECT_NAME}_node ${${PROJECT_NAME}_LIBRARIES})

add_library(${PROJECT_NAME}_hw_controller
  src/sim_hw_controller.cpp
  source/sim_hw_controller.h
  source/sim_hw_controller.hpp
)

target_link_libraries(${PROJECT_NAME}_hw_controller ${${PROJECT_NAME}_LIBRARIES})

install(TARGETS ${PROJECT_NAME}_hw_controller
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY source/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING REGEX ".*\\.h(pp)?"
  PATTERN ".svn" EXCLUDE
)

install(FILES
  sim_hw_controller_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


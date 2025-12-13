cmake_minimum_required(VERSION 3.0.2)
project(sim)

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)
set(PX_BUILD_TYPE checked) 

if (PX_BUILD_TYPE STREQUAL "debug" OR PX_BUILD_TYPE STREQUAL "checked" OR PX_BUILD_TYPE STREQUAL "release" OR PX_BUILD_TYPE STREQUAL "profile")
  message("Building with PX_BUILD_TYPE=${PX_BUILD_TYPE}")
else()
  message(FATAL_ERROR "PX_BUILD_TYPE must be one of debug, checked, or release")
endif()

add_compile_definitions(NDEBUG)

find_package(catkin REQUIRED
  # ros stack
  roscpp
  tf
  # parsing
  kdl_parser
  # messages
  geometry_msgs
  sensor_msgs
  cartesian_control_msgs
  dynamic_reconfigure
  # hw controller
  pluginlib
  combined_robot_hw
  controller_manager
  controller_interface
  # moveit stack
  moveit_core
  moveit_setup_assistant
)

find_package(ASSIMP REQUIRED)
find_package(GSL REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/SimControl.cfg
  cfg/SimGrasp.cfg
  cfg/SimThrows.cfg
)

catkin_package(
  INCLUDE_DIRS 
    include
  LIBRARIES 
    sim_api
    sim_hw_controller
  CATKIN_DEPENDS
    pluginlib
    combined_robot_hw
    controller_manager
    controller_interface
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  $ENV{PX_ROOT_DIR}/include
  $ENV{PX_ROOT_DIR}/pvdruntime
  )

add_executable(${PROJECT_NAME}_combined_hw_interface src/${PROJECT_NAME}_combined_hw_interface.cpp)
  
target_link_libraries(${PROJECT_NAME}_combined_hw_interface ${catkin_LIBRARIES})

set(${PROJECT_NAME}_LIBRARIES 
  ${catkin_LIBRARIES} 
  ${ASSIMP_LIBRARIES}
  ${GSL_LIBRARIES}
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXExtensions_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysX_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXPvdSDK_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCharacterKinematic_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCooking_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCommon_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXFoundation_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPVDRuntime_64.so
)

if (CUDA STREQUAL "CUDA-NOTFOUND")
  message(WARNING "CUDA not found, skipping CUDA libraries")
else()
  message("CUDA found, adding CUDA libraries")
  set(${PROJECT_NAME}_LIBRARIES "${${PROJECT_NAME}_LIBRARIES};$ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXGpu_64.so;libcuda.so")
endif()

add_library(${PROJECT_NAME}_api
  src/sim_api.cpp
)

target_link_libraries(${PROJECT_NAME}_api ${${PROJECT_NAME}_LIBRARIES})

add_executable(${PROJECT_NAME}_node src/sim_node.cpp)

target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_api)

add_library(${PROJECT_NAME}_hw_controller
  src/sim_hw_controller.cpp
)

target_link_libraries(${PROJECT_NAME}_hw_controller ${${PROJECT_NAME}_LIBRARIES} ${PROJECT_NAME}_api)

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


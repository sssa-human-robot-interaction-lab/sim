cmake_minimum_required(VERSION 3.0.2)
project(sim)

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)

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
)

find_package(Threads REQUIRED)
find_package(VTK REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/SimControl.cfg
)

include_directories(
  source
  # include
  ${catkin_INCLUDE_DIRS}
  $ENV{PX_ROOT_DIR}/include
  ${VTK_INCLUDE_DIRS}
  )

set(${PROJECT_NAME}_LIBRARIES
  ${catkin_LIBRARIES}
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXExtensions_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysX_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXPvdSDK_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXVehicle_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXCharacterKinematic_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXCooking_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXCommon_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXFoundation_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/checked/libPhysXGpu_64.so
  ${VTK_LIBRARIES}
  Threads::Threads dl glut GL GLU GLEW
)

add_executable(${PROJECT_NAME}_node src/sim.cpp)

target_link_libraries(${PROJECT_NAME}_node ${${PROJECT_NAME}_LIBRARIES} -pg)

target_compile_options(${PROJECT_NAME}_node PRIVATE -pg -Wno-unknown-warning-option -Wno-inconsistent-missing-override)

add_executable(${PROJECT_NAME}_control_node src/sim_control.cpp)

target_link_libraries(${PROJECT_NAME}_control_node ${catkin_LIBRARIES})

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

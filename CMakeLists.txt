cmake_minimum_required(VERSION 3.0.2)
project(sim)

set(CXX /usr/bin/clang++)
set(C /usr/bin/clang)
set(PX_BUILD_TYPE checked)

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
find_package(assimp REQUIRED)
find_package(cllin_ocp REQUIRED)

# find_library(cllin_ocp REQUIRED libcllin_ocp.so)

message(cllin_ocp_INCLUDE_DIRS: ${cllin_ocp_INCLUDE_DIRS})
message(cllin_ocp_LIBRARIES: ${cllin_ocp_LIBRARIES})

generate_dynamic_reconfigure_options(
  cfg/SimControl.cfg
  cfg/SimThrows.cfg
)

include_directories(
  source
  # include
  ${catkin_INCLUDE_DIRS}
  $ENV{PX_ROOT_DIR}/include
  ${VTK_INCLUDE_DIRS}
  ${cllin_ocp_INCLUDE_DIRS}
  )

add_library(px
  source/px/SnippetCamera.cpp
  source/px/SnippetFontRenderer.cpp
  source/px/SnippetPhysicsRender.hpp
  source/px/SnippetRender.cpp
)

target_link_libraries(px Threads::Threads dl cuda glut GL GLU GLEW)

target_compile_options(px PRIVATE -Wno-unknown-warning-option)

set(${PROJECT_NAME}_LIBRARIES px 
  ${catkin_LIBRARIES} 
  ${VTK_LIBRARIES}
  ${cllin_ocp_LIBRARIES} 
  Threads::Threads 
  dl glut GL GLU GLEW assimp
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXExtensions_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysX_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXPvdSDK_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXVehicle_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCharacterKinematic_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCooking_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXCommon_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXFoundation_static_64.a
  $ENV{PX_ROOT_DIR}/bin/linux.clang/${PX_BUILD_TYPE}/libPhysXGpu_64.so
)

add_executable(${PROJECT_NAME}_node src/sim_node.cpp)

target_link_libraries(${PROJECT_NAME}_node ${${PROJECT_NAME}_LIBRARIES} -pg)

target_compile_options(${PROJECT_NAME}_node PRIVATE -pg -Wno-unknown-warning-option -Wno-inconsistent-missing-override)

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


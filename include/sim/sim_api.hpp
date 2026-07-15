// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_API_H
#define SIM_API_H

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace sim
{

  float SimLoopHz();

  void SimReset();

  void SimCleanupPhysics();

  bool SimAdvanceTimed();

  void SimROSInitSilent();

  bool SimROSInit(std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node, const float& loop_hz, const std::string& urdf_string);

  void SimSetJointSpeedScale(float joint_scale);

  void SimSetTaskSpeedScale(float task_scale);

  void SimSetGripperAttachmentScale(float scale_attachment);

  void SimSetGripperDamping(float gripper_damping);

  void SimSetGripperCompliance(float gripper_compliance);

  bool SimSetHomeNamed(std::vector<std::string> name, std::vector<double> position);

  bool SimSetHome(std::vector<float> position);

  void SimAddObstacle(geometry_msgs::msg::TransformStamped transform);

  void SimAddDynamicObstacle(geometry_msgs::msg::TransformStamped transform, geometry_msgs::msg::Vector3 velocity);

  void SimSetTargetPose(geometry_msgs::msg::TransformStamped transform);

  void SimSetTargetPose(geometry_msgs::msg::TransformStamped::SharedPtr transform_ptr);

  void SimSetTargetJointState(sensor_msgs::msg::JointState joint_state);

  void SimSetTargetJointState(sensor_msgs::msg::JointState::SharedPtr joint_state_ptr);

  sensor_msgs::msg::JointState SimJointState();

  std::vector<std::string> SimJointNames();

  // HW Controller - ptr functions
  void SimArticulationPtrs(std::vector<void*>* articulation_ptrs);

  void SimApplyArticulationCache(void* articulation_ptr);

  uint8_t SimJointCacheId(void* articulation_ptr, std::string name);

  uint8_t SimArticulationDofs(void* articulation_ptr);

  void SimCacheJointPosition(void* articulation_ptr, uint8_t id, float position);

  void SimCacheJointVelocity(void* articulation_ptr, uint8_t id, float velocity);

  // HW Controller - non-ptr functions  
  bool SimStepTimed();

  float SimLastComputationTime();
  
  uint8_t SimJointCount();

  bool SimJointIsActive(std::string name);
  
  uint8_t SimJointId(std::string name);
  
  bool SimHasJoint(std::string name);

  std::string SimJointName(uint8_t id);
  
  float SimJointVelocity(std::string name);

  void SimSetJointVelocity(std::string name, float velocity);

  float SimJointPosition(std::string name);

  void SimSetJointPosition(std::string name, float position);

  bool SimSetJointLimits(std::map<std::string, float> current);

  bool SimSimpleRevoluteJointType(std::string name);

  bool SimChainRevoluteJointType(std::string name);

  void SimROSTfTimerCallback(tf2_ros::Buffer* buffer);

} // namespace sim

#endif // SIM_API_H
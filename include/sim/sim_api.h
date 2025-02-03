#ifndef SIM_API_H
#define SIM_API_H

#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/JointState.h>

namespace sim
{

  float SimLoopHz();

  void SimReset();

  void SimCleanupPhysics();

  bool SimAdvanceTimed();

  void SimROSInitSilent();

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private);

  void SimROSInitStack(ros::NodeHandle nh);

  void SimSetSpeedScale(float task_scale, float joint_scale);

  bool SimSetHomeNamed(std::vector<std::string> name, std::vector<double> position);

  bool SimSetHome(std::vector<float> position);

  void SimAddObstacle(geometry_msgs::TransformStamped transform);

  void SimAddDynamicObstacle(geometry_msgs::TransformStamped transform, geometry_msgs::Vector3 velocity);

  void SimSetTargetPose(geometry_msgs::TransformStamped transform);

  sensor_msgs::JointState SimJointState();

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
  
  uint8_t SimJointCount();
  
  uint8_t SimJointId(std::string name);
  
  bool SimHasJoint(std::string name);

  std::string SimJointName(uint8_t id);
  
  float SimJointVelocity(std::string name);

  void SimSetJointVelocity(std::string name, float velocity);

  void SimSetJointPosition(std::string name, float position);

  void SimSetJointLimits(std::string name, float min_position, float max_position);

  bool SimSimpleRevoluteJointType(std::string name);

  bool SimChainRevoluteJointType(std::string name);

  void SimApplyJointPosition(std::string name);

  void SimApplyJointVelocity(std::string name);

} // namespace sim

#endif // SIM_API_H
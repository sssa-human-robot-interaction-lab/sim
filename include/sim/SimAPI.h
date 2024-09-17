#ifndef SIM_API_H
#define SIM_API_H

#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/JointState.h>

namespace sim
{

  float SimLoopHz();
  
  void SimCleanupPhysics();

  bool SimStepTimed();

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private);

  void SimROSInitStack(ros::NodeHandle nh);

  void SimSetVelocityGain(float gain_scale);

  void SimSetSpeedScale(float scale);

  bool SimSetHome(std::vector<std::string> name, std::vector<double> position);

  bool SimSetHome(std::vector<float> position);

  void SimClearObstacles();

  void SimAddObstacle(geometry_msgs::TransformStamped transform);

  void SimAddDynamicObstacle(geometry_msgs::TransformStamped transform, geometry_msgs::Vector3 velocity);

  void SimSetTargetPose(geometry_msgs::TransformStamped transform);

  sensor_msgs::JointState SimJointState();

  std::vector<std::string> SimJointNames();

} // namespace sim

#endif // SIM_API_H
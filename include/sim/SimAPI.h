#ifndef SIM_API_H
#define SIM_API_H

#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/JointState.h>

namespace sim
{

  float SimLoopHz();
  
  void SimCleanupPhysics();

  void SimStepTimed();

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private);

  void SimROSInitParams(ros::NodeHandle nh);

  bool SimSetHome(std::vector<std::string> name, std::vector<double> position);

  bool SimSetHome(std::vector<float> position);

  void SimClearObstacles();

  void SimAddObstacle(geometry_msgs::TransformStamped transform);

  void SimSetTargetPose(geometry_msgs::TransformStamped transform);

  sensor_msgs::JointState SimJointState();

  std::vector<std::string> SimJointNames();

} // namespace sim

#endif // SIM_API_H
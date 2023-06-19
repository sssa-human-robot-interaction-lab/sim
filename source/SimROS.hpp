#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/JointState.h>


namespace sim
{
  void SimROSOk()
  {
    ros::Rate r(100);
    while(ros::ok())
      r.sleep();
    gRunning = false;
  }

  void SimROSPoseCallback(const geometry_msgs::Pose::ConstPtr& msg)
  {
    gPose->p.x = msg->position.x;
    gPose->p.y = msg->position.y;
    gPose->p.z = msg->position.z;
    gPose->q.x = msg->orientation.x;
    gPose->q.y = msg->orientation.y;
    gPose->q.z = msg->orientation.z;
    gPose->q.w = msg->orientation.w;
  }

  void SimROSTimerCallback(const ros::TimerEvent& event, ros::Publisher& pub)
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp = ros::Time::now();
    for(std::map<std::string, float>::iterator it = gAngles->begin(); it != gAngles->end(); ++it)
    {
      joint_state.name.push_back(it->first);
      joint_state.position.push_back(it->second);
    }
    pub.publish(joint_state);
  }

} // namespace sim

#endif // SIM_ROS_HPP
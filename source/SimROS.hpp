#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/JointState.h>
#include <cartesian_control_msgs/CartesianTrajectoryPoint.h>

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

  void SimROSTimerCallback(const ros::TimerEvent& event, ros::Publisher& jpub, ros::Publisher& epub)
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp = ros::Time::now();
    for(std::map<std::string, float>::iterator it = gAngles->begin(); it != gAngles->end(); ++it)
    {
      joint_state.name.push_back(it->first);
      joint_state.position.push_back(it->second);
      joint_state.velocity.push_back(gSpeed->at(it->first));
    }
    jpub.publish(joint_state);

    cartesian_control_msgs::CartesianTrajectoryPoint point;
    point.pose.position.x = gPose->p.x;
    point.pose.position.y = gPose->p.y;
    point.pose.position.z = gPose->p.z;
    point.pose.orientation.x = gPose->q.x;
    point.pose.orientation.y = gPose->q.y;
    point.pose.orientation.z = gPose->q.z;
    point.pose.orientation.w = gPose->q.w;

    point.twist.linear.x = gTwist->linear.x;
    point.twist.linear.y = gTwist->linear.y;
    point.twist.linear.z = gTwist->linear.z;
    point.twist.angular.x = gTwist->angular.x;
    point.twist.angular.y = gTwist->angular.y;
    point.twist.angular.z = gTwist->angular.z;

    epub.publish(point);
    
  }

} // namespace sim

#endif // SIM_ROS_HPP
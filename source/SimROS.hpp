#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/WrenchStamped.h>
#include <sensor_msgs/JointState.h>
#include <cartesian_control_msgs/CartesianTrajectoryPoint.h>
#include <dynamic_reconfigure/server.h>
#include <visualization_msgs/Marker.h>

#include <sim/SimControlConfig.h>

#include "SimMath.hpp"

namespace sim
{
  void SimROSOk()
  {
    ros::Rate r(100);
    while(ros::ok())
      r.sleep();
    gRunning = false;
  }

  visualization_msgs::Marker SimBoxMarker(PxRigidStatic &box, float size, const char* target_frame)
  {
    visualization_msgs::Marker marker;
    marker.header.frame_id = target_frame;
    marker.header.stamp = ros::Time::now();
    marker.ns = "box";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::CUBE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = box.getGlobalPose().p.x;
    marker.pose.position.y = box.getGlobalPose().p.y;
    marker.pose.position.z = box.getGlobalPose().p.z;
    marker.pose.orientation.x = box.getGlobalPose().q.x;
    marker.pose.orientation.y = box.getGlobalPose().q.y;
    marker.pose.orientation.z = box.getGlobalPose().q.z;
    marker.pose.orientation.w = box.getGlobalPose().q.w;
    marker.scale.x = size;
    marker.scale.y = size;
    marker.scale.z = size;
    marker.color.a = 1.f;
    marker.color.r = 1.f;
    return marker;
  }


  void SimControlCallback(sim::SimControlConfig &config, uint32_t level) {
    
    gCoefficients->kpf = config.kpf;
    gCoefficients->kdf = config.kdf;
    gCoefficients->kpt = config.kpt;
    gCoefficients->kdt = config.kdt;
    gCoefficients->ldamp = config.ldamp;
    gCoefficients->ldampexp = config.ldampexp;
    gCoefficients->edamp = config.edamp;
    gCoefficients->edampexp = config.edampexp;
    gCoefficients->cstiff = config.cstiff;
    gCoefficients->cdamp = config.cdamp;
    gCoefficients->cstiffexp = config.cexp;
    gCoefficients->dt = config.dt;
    gCoefficients->mass = config.mass;
    gCoefficients->ee_mass = config.ee_mass;
    gCoefficients->rdamp = config.rdamp;

    gUpdateCoefficients = true;
  }

  void SimROSPoseCallback(const geometry_msgs::Pose::ConstPtr& msg)
  {
    gTargetPose->p.x = msg->position.x;
    gTargetPose->p.y = msg->position.y;
    gTargetPose->p.z = msg->position.z;
    gTargetPose->q.x = msg->orientation.x;
    gTargetPose->q.y = msg->orientation.y;
    gTargetPose->q.z = msg->orientation.z;
    gTargetPose->q.w = msg->orientation.w;
    // if(SimQuaternionDistance(gPose->q,gTargetPose->q) > SimQuaternionDistance(gPose->q,-gTargetPose->q))
    // {
    //   gTargetPose->q *= -1.f;
    // }
  }

  void SimROSTimerCallback(const ros::TimerEvent& event, ros::Publisher& jpub, ros::Publisher& epub, ros::Publisher& wpub, ros::Publisher& spub, ros::Publisher& mpub)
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

    geometry_msgs::WrenchStamped wrench;
    wrench.header.stamp = ros::Time::now();
    wrench.header.frame_id = "tool0";
    wrench.wrench.force.x = gWrench->force.x;
    wrench.wrench.force.y = gWrench->force.y;
    wrench.wrench.force.z = gWrench->force.z;
    wrench.wrench.torque.x = gWrench->torque.x;
    wrench.wrench.torque.y = gWrench->torque.y;
    wrench.wrench.torque.z = gWrench->torque.z;

    wpub.publish(wrench);

    std_msgs::Float64MultiArray limits;
    for (std::map<std::string, float>::iterator it = gDamp->begin(); it != gDamp->end(); ++it)
    {
      limits.data.push_back(it->second);
    }

    spub.publish(limits);

    std_msgs::Float64MultiArray material;
    material.data.push_back(gMaterial->getRestitution());
    material.data.push_back(gMaterial->getDamping());

    mpub.publish(material);
    
  }

} // namespace sim

#endif // SIM_ROS_HPP
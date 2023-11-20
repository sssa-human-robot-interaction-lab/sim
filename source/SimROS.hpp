#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <sensor_msgs/JointState.h>
#include <cartesian_control_msgs/CartesianTrajectoryPoint.h>
#include <dynamic_reconfigure/server.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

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

  void SimROSRvizThrowCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    PxTransform pose;
    pose.p.x = msg->pose.position.x;
    pose.p.y = msg->pose.position.y;
    pose.p.z = msg->pose.position.z;
    pose.q.x = msg->pose.orientation.x;
    pose.q.y = msg->pose.orientation.y;
    pose.q.z = msg->pose.orientation.z;
    pose.q.w = msg->pose.orientation.w;
    pose.p = pose.p + pose.q.rotate(PxVec3(0.f,0.f,-0.5f));
    gThrowsAdd->push(pose);

    ros::Duration(0.3f).sleep();
  }

  void SimROSVisualizationTimerCallback(const ros::TimerEvent& event, ros::Publisher& pub)
  {
    int i = 0;
    std::deque<PxTransform> throws = *gThrowsTransforms;
    visualization_msgs::MarkerArray markers;
    while(throws.size())
    {
      PxTransform pose = throws.front();
      visualization_msgs::Marker marker;
      marker.header.frame_id = "world";
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = pose.p.x;
      marker.pose.position.y = pose.p.y;
      marker.pose.position.z = pose.p.z;
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.1f;
      marker.scale.y = 0.1f;
      marker.scale.z = 0.1f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.color.g = 1.f;
      marker.color.b = 1.f;
      marker.lifetime = ros::Duration(0.1f);
      markers.markers.push_back(marker);
      throws.pop_front();
      i++;
    }
    while(gThrowsContacts->size())
    {
      PxVec3 contact = gThrowsContacts->front();
      visualization_msgs::Marker marker;
      marker.header.frame_id = "world";
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = contact.x;
      marker.pose.position.y = contact.y;
      marker.pose.position.z = contact.z;
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      gThrowsContacts->pop_front();
      i++;
    }
    pub.publish(markers);
  }



  void SimROSConfigCallback(sim::SimControlConfig &config, uint32_t level) {
    
    gCoefficients->gain = config.gain;
    gCoefficients->lambda = config.lambda;
    gCoefficients->rest = config.rest;
    gCoefficients->dt = config.dt;
    gCoefficients->scale = config.scale;
    gCoefficients->stiff = config.stiff;
    gCoefficients->damp = config.damp;
    gCoefficients->prec = config.prec;
    gCoefficients->pinv = SimInv(config.pinv);
    gCoefficients->drive = PxArticulationDriveType::Enum(config.drive);

    gUpdateDrives = true;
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

  void SimROSWrenchCallback(const geometry_msgs::Wrench::ConstPtr& msg)
  {
    gWrench->force.x = msg->force.x;
    gWrench->force.y = msg->force.y;
    gWrench->force.z = msg->force.z;
    gWrench->torque.x = msg->torque.x;
    gWrench->torque.y = msg->torque.y;
    gWrench->torque.z = msg->torque.z;
  }

  void SimROSTimerCallback(const ros::TimerEvent& event, ros::Publisher& jpub, ros::Publisher& epub, ros::Publisher& mpub)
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

    std_msgs::Float64MultiArray material;
    material.data.resize(5);
    if(gTimeStepMsec->size() > 0)
      material.data[0] = gTimeStepMsec->back();
    material.data[1] = gSeparationInv;
    material.data[2] = gSeparationsFilter->get();
    material.data[3] = -gMaterial->getRestitution();
    material.data[4] = gMaterial->getDamping();

    mpub.publish(material);
    
  }

} // namespace sim

#endif // SIM_ROS_HPP
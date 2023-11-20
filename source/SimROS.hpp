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
  struct SimROSPublishers
  {
    SimROSPublishers(ros::NodeHandle& nh)
    {
      joint_states = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
      pose = nh.advertise<cartesian_control_msgs::CartesianTrajectoryPoint>("pose", 1);
      simulation_data = nh.advertise<std_msgs::Float64MultiArray>("simulation_data", 1);
      throw_markers = nh.advertise<visualization_msgs::MarkerArray>("throw_markers", 10, true);
    }
    ros::Publisher joint_states;
    ros::Publisher pose;
    ros::Publisher simulation_data;
    ros::Publisher throw_markers;
  };

  void SimROSOk()
  {
    ros::Rate r(100);
    while(ros::ok())
      r.sleep();
    gRunning = false;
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
      marker.header.frame_id = gRoot;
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
      marker.header.frame_id = gRoot;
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
    gCoefficients->hw_gain = config.hw_gain;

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
    *gTargetPose = (*gFixedFrameTransform)*(*gTargetPose);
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

  void SimROSTimerCallback(const ros::TimerEvent& event, const SimROSPublishers* pub)
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp = ros::Time::now();
    for(std::map<std::string, float>::iterator it = gAngles->begin(); it != gAngles->end(); ++it)
    {
      joint_state.name.push_back(it->first);
      joint_state.position.push_back(it->second);
      joint_state.velocity.push_back(gSpeed->at(it->first));
    }
    pub->joint_states.publish(joint_state);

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

    pub->pose.publish(point);

    std_msgs::Float64MultiArray simulation_data;
    simulation_data.data.resize(5);
    if(gTimeStepMsec->size() > 0)
      simulation_data.data[0] = gTimeStepMsec->back();
    simulation_data.data[1] = gSeparationInv;
    simulation_data.data[2] = gSeparationsFilter->get();
    simulation_data.data[3] = -gMaterial->getRestitution();
    simulation_data.data[4] = gMaterial->getDamping();

    pub->simulation_data.publish(simulation_data);
    
  }

  struct SimROSDynamicReconfigure
  {
    SimROSDynamicReconfigure(ros::NodeHandle& nh)
    {
      dynamic_reconfigure::Server<sim::SimControlConfig>::CallbackType f;
      f = boost::bind(&sim::SimROSConfigCallback, _1, _2);
      server.setCallback(f);
    }
    dynamic_reconfigure::Server<sim::SimControlConfig> server;
  };
  struct SimROSSubscribers
  {
    SimROSSubscribers(ros::NodeHandle& nh)
    {
      pose = nh.subscribe<geometry_msgs::Pose>("target_pose", 1, sim::SimROSPoseCallback);
      wrench = nh.subscribe<geometry_msgs::Wrench>("target_wrench", 1, sim::SimROSWrenchCallback);
      throws = nh.subscribe<geometry_msgs::PoseStamped>("throws", 1, sim::SimROSRvizThrowCallback);
    }
    ros::Subscriber pose;
    ros::Subscriber wrench;
    ros::Subscriber throws;
  };

  struct SimROSTimers
  {
    SimROSTimers(ros::NodeHandle& nh, const SimROSPublishers* pub)
    {
      update = nh.createTimer(ros::Duration(0.01), boost::bind(sim::SimROSTimerCallback, _1, pub));
      throws = nh.createTimer(ros::Duration(0.03), boost::bind(sim::SimROSVisualizationTimerCallback, _1, pub->throw_markers));
    }
    ros::Timer update;
    ros::Timer throws;
  };

} // namespace sim

#endif // SIM_ROS_HPP
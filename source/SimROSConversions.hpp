// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_ROS_CONVERSIONS_HPP
#define SIM_ROS_CONVERSIONS_HPP

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

#include "SimMath.hpp"

namespace sim
{

  PxVec3 SimROSMsgToPx(const geometry_msgs::msg::Point &msg)
  {
    return PxVec3(msg.x, msg.y, msg.z);
  }

  PxVec3 SimROSMsgToPx(const geometry_msgs::msg::Vector3 &msg)
  {
    return PxVec3(msg.x, msg.y, msg.z);
  }

  PxVec3 SimROSMsgToPx(const urdf::Vector3 &vec)
  {
    return PxVec3(vec.x, vec.y, vec.z);
  }

  PxQuat SimROSMsgToPx(const geometry_msgs::msg::Quaternion &msg)
  {
    return PxQuat(msg.x, msg.y, msg.z, msg.w);
  }

  PxQuat SimROSMsgToPx(const urdf::Rotation &rot)
  {
    return PxQuat(rot.x, rot.y, rot.z, rot.w);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::Point &trans, const geometry_msgs::msg::Quaternion &rot)
  {
    return PxTransform(SimROSMsgToPx(trans), SimROSMsgToPx(rot));
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::Vector3 &trans, const geometry_msgs::msg::Quaternion &rot)
  {
    return PxTransform(SimROSMsgToPx(trans), SimROSMsgToPx(rot));
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::Pose &msg)
  {
    return SimROSMsgToPx(msg.position, msg.orientation);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::PoseStamped &msg)
  {
    return SimROSMsgToPx(msg.pose);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::Transform &msg)
  {
    return SimROSMsgToPx(msg.translation, msg.rotation);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::msg::TransformStamped &msg)
  {
    return SimROSMsgToPx(msg.transform);
  }

  PxTransform SimROSMsgToPx(const urdf::Pose &pose)
  {
    return PxTransform(SimROSMsgToPx(pose.position), SimROSMsgToPx(pose.rotation));
  }

  PxSpatialForce SimROSMsgToPx(const geometry_msgs::msg::Wrench &msg)
  {
    PxSpatialForce force;
    force.force = SimROSMsgToPx(msg.force);
    force.torque = SimROSMsgToPx(msg.torque);
    return force;
  }

  PxSpatialForce SimROSMsgToPx(const geometry_msgs::msg::WrenchStamped &msg)
  {
    return PxSpatialForce(SimROSMsgToPx(msg.wrench));
  }

  template <class T, class M>
  T SimPxToROSMsg(const M &msg)
  {
    return T();
  }

  template <>
  geometry_msgs::msg::Point SimPxToROSMsg<geometry_msgs::msg::Point>(const PxVec3 &vec)
  {
    geometry_msgs::msg::Point msg;
    msg.x = vec.x;
    msg.y = vec.y;
    msg.z = vec.z;
    return msg;
  }

  template <>
  geometry_msgs::msg::Vector3 SimPxToROSMsg<geometry_msgs::msg::Vector3>(const PxVec3 &vec)
  {
    geometry_msgs::msg::Vector3 msg;
    msg.x = vec.x;
    msg.y = vec.y;
    msg.z = vec.z;
    return msg;
  }

  template <>
  geometry_msgs::msg::Quaternion SimPxToROSMsg<geometry_msgs::msg::Quaternion>(const PxQuat &quat)
  {
    geometry_msgs::msg::Quaternion msg;
    msg.x = quat.x;
    msg.y = quat.y;
    msg.z = quat.z;
    msg.w = quat.w;
    return msg;
  }

  template <>
  geometry_msgs::msg::Pose SimPxToROSMsg<geometry_msgs::msg::Pose>(const PxTransform &transform)
  {
    geometry_msgs::msg::Pose msg;
    msg.position = SimPxToROSMsg<geometry_msgs::msg::Point>(transform.p);
    msg.orientation = SimPxToROSMsg<geometry_msgs::msg::Quaternion>(PxQuat(transform.q));
    return msg;
  }

  template <>
  geometry_msgs::msg::Transform SimPxToROSMsg<geometry_msgs::msg::Transform>(const PxTransform &transform)
  {
    geometry_msgs::msg::Transform msg;
    msg.translation = SimPxToROSMsg<geometry_msgs::msg::Vector3>(transform.p);
    msg.rotation = SimPxToROSMsg<geometry_msgs::msg::Quaternion>(PxQuat(transform.q));
    return msg;
  }

  template <>
  geometry_msgs::msg::Wrench SimPxToROSMsg<geometry_msgs::msg::Wrench>(const PxSpatialForce &force)
  {
    geometry_msgs::msg::Wrench msg;
    msg.force = SimPxToROSMsg<geometry_msgs::msg::Vector3>(force.force);
    msg.torque = SimPxToROSMsg<geometry_msgs::msg::Vector3>(force.torque);
    return msg;
  }

  template <>
  geometry_msgs::msg::Twist SimPxToROSMsg<geometry_msgs::msg::Twist>(const PxSpatialVelocity &velocity)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear = SimPxToROSMsg<geometry_msgs::msg::Vector3>(velocity.linear);
    msg.angular = SimPxToROSMsg<geometry_msgs::msg::Vector3>(velocity.angular);
    return msg;
  }

} // namespace sim

#endif // SIM_ROS_CONVERSIONS_HPP
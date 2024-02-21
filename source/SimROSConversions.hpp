#ifndef SIM_ROS_CONVERSIONS_HPP
#define SIM_ROS_CONVERSIONS_HPP

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/WrenchStamped.h>

#include "SimMath.hpp"

namespace sim
{

  PxVec3 SimROSMsgToPx(const geometry_msgs::Point &msg)
  {
    return PxVec3(msg.x, msg.y, msg.z);
  }

  PxVec3 SimROSMsgToPx(const geometry_msgs::Vector3 &msg)
  {
    return PxVec3(msg.x, msg.y, msg.z);
  }

  PxQuat SimROSMsgToPx(const geometry_msgs::Quaternion &msg)
  {
    return PxQuat(msg.x, msg.y, msg.z, msg.w);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::Point &trans, const geometry_msgs::Quaternion &rot)
  {
    return PxTransform(SimROSMsgToPx(trans), SimROSMsgToPx(rot));
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::Vector3 &trans, const geometry_msgs::Quaternion &rot)
  {
    return PxTransform(SimROSMsgToPx(trans), SimROSMsgToPx(rot));
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::Pose &msg)
  {
    return SimROSMsgToPx(msg.position, msg.orientation);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::PoseStamped &msg)
  {
    return SimROSMsgToPx(msg.pose);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::Transform &msg)
  {
    return SimROSMsgToPx(msg.translation, msg.rotation);
  }

  PxTransform SimROSMsgToPx(const geometry_msgs::TransformStamped &msg)
  {
    return SimROSMsgToPx(msg.transform);
  }

  PxSpatialForce SimROSMsgToPx(const geometry_msgs::Wrench &msg)
  {
    PxSpatialForce force;
    force.force = SimROSMsgToPx(msg.force);
    force.torque = SimROSMsgToPx(msg.torque);
    return force;
  }

  PxSpatialForce SimROSMsgToPx(const geometry_msgs::WrenchStamped &msg)
  {
    return PxSpatialForce(SimROSMsgToPx(msg.wrench));
  }

} // namespace sim

#endif // SIM_ROS_CONVERSIONS_HPP
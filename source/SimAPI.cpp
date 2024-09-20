#include "sim/SimAPI.h"

#include "SimInit.hpp"

namespace sim
{

  void SimCleanupPhysics()
  {
    cleanupPhysics();
  }

  float SimLoopHz()
  {
    return gParams->loop_hz;
  }

  bool SimStepTimed()
  {
    return gTimes->time<bool>(stepPhysics, &gTimes->total);
  }

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private)
  {
    	gParams = new SimInitParams();
      
      if(nh_private.hasParam("loop_hz"))
      {
        nh_private.getParam("loop_hz", gParams->loop_hz);
      }

      if(nh_private.hasParam("horizon"))
      {
        nh_private.getParam("horizon", gParams->horizon);
      }

      if(nh_private.hasParam("substeps"))
      {
        nh_private.getParam("substeps", gParams->substeps);
      }

      if(nh_private.hasParam("contact_threshold"))
      {
        float contact_threshold;
        nh_private.getParam("contact_threshold", contact_threshold);
        gParams->contact_rest_offset = contact_threshold/2.f;
      }
      
      return SimInit(nh);
  }

  void SimROSInitStack(ros::NodeHandle nh)
  {
    rSim = new SimROS(nh, gParams->loop_hz);
    rSim->pub->publish_params();
  }

  void SimSetSpeedScale(float scale)
  {
    jScaleConfig = scale;
  }

  void SimSetVelocityGain(float gain_scale)
  {
    gCoefficients->task = SimTask::eVELOCITY;
    SimComputeGains(SimTask::eVELOCITY, gParams->horizon, &gCoefficients->gain, &gCoefficients->damping);
    gCoefficients->gain *= gain_scale;
  }

  bool SimSetHome(std::vector<std::string> name, std::vector<double> position)
  {
    for (auto name_ : name)
    {
      if (gJointsData->find(name_) == gJointsData->end())
      {
        ROS_ERROR_STREAM("Joint '" << name_ << "' not found in home position.");
        return false;
      }
    }
    if (name.size() != position.size())
    {
      ROS_ERROR_STREAM("Number of joint names and home positions do not match.");
      return false;
    }
    for (int i = 0; i < name.size(); i++)
    {
      gJointsData->at(name[i]).position_ptr = new PxReal(position[i]);
    }
    sim::SimStepFk();
    return true;
  }

  bool SimSetHome(std::vector<float> position)
  {
    std::vector<std::string> names;
    std::vector<double> position_;
    for (auto joint : *gJointsData)
    {
      names.push_back(joint.first);
      position_.push_back(position[joint.second.id]);
    }
    return SimSetHome(names, position_);
  }

  void SimClearObstacles()
  {
    for (auto it : *gObstacles)
    {
      gScene->removeActor(*it.second);
      it.second->release();
    }
    gObstacles->clear();
    gObstaclesTransforms->clear();
  }

  void SimAddObstacle(geometry_msgs::TransformStamped transform)
  {
    boost::shared_ptr<geometry_msgs::TransformStamped> transform_ptr(new geometry_msgs::TransformStamped(transform));
    SimROSObstacleCallback(transform_ptr);
  }

  void SimAddDynamicObstacle(geometry_msgs::TransformStamped transform, geometry_msgs::Vector3 velocity)
  {
    createThrow(SimROSMsgToPx(transform), PxSphereGeometry(0.1f), SimROSMsgToPx(velocity));
  }

  void SimSetTargetPose(geometry_msgs::TransformStamped transform)
  {
    boost::shared_ptr<geometry_msgs::TransformStamped> transform_ptr(new geometry_msgs::TransformStamped(transform));
    SimROSPoseCallback(transform_ptr);
  }

  sensor_msgs::JointState SimJointState()
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp.nsec = gTimes->total * 1e6;
    joint_state.name.resize(gJointsData->size());
    joint_state.position.resize(gJointsData->size());
    joint_state.velocity.resize(gJointsData->size());
    joint_state.effort.resize(gJointsData->size());
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      joint_state.name[it->second.id] = it->first;
      joint_state.position[it->second.id] = it->second.position;
      joint_state.velocity[it->second.id] = it->second.velocity;
      joint_state.effort[it->second.id] = it->second.px_action;
    }
    return joint_state;
  }

  std::vector<std::string> SimJointNames()
  {
    return SimJointState().name;
  }

} // namespace sim

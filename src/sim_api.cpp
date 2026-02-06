#include <sim/sim_api.h>

#include "../source/SimInit.hpp"  
#include "../source/SimPhysics.hpp"

#if OMNI_PVD
#include <boost/filesystem.hpp>
#endif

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

  void SimReset()
  {
    for (auto it : *gThrows)
    {
      gScene->removeActor(*it);
      it->release();
    }
    gThrows->clear();
    for (auto it : *gThrowsShadows)
    {
      gScene->removeActor(*it);
      it->release();
    }
    gThrowsShadows->clear();
    gThrowsTransforms->clear();

    for(auto it : *gObstacles)
    {
      gScene->removeActor(*it.second);
      it.second->release();
    }
    gObstacles->clear();
    gObstaclesTransforms->clear();

    for (auto it : gArticulationPtrBuffer)
    {
      it->clear();
    }
  }

  bool SimAdvanceTimed()
  {
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total)) return false;
    SimStepFk();
    return true;
  }

  bool SimROSCppInit()
  {
    int argc = 0;
    ros::init(argc, nullptr, "sim_cpp");  
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    return SimROSInit(nh, nh_private);
  }

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private)
  {
    	gParams = new SimInitParams();  
      
      if(nh_private.hasParam("loop_hz"))
      {
        nh_private.getParam("loop_hz", gParams->loop_hz);
      }
      else
      {
        ROS_ERROR_STREAM("Failed to retrieve loop_hz");
        return false;
      }

      if(nh_private.hasParam("horizon"))
      {
        nh_private.getParam("horizon", gParams->horizon);
      }
      else
      {
        ROS_ERROR_STREAM("Failed to retrieve horizon");
        return false;
      }

      if(nh_private.hasParam("substeps"))
      {
        nh_private.getParam("substeps", gParams->substeps);
      }
      else
      {
        ROS_ERROR_STREAM("Failed to retrieve substeps");
        return false;
      }

      if(nh_private.hasParam("contact_threshold"))
      {
        float contact_threshold;
        nh_private.getParam("contact_threshold", contact_threshold);
        gParams->contact_rest_offset = contact_threshold/2.f;
      }
      else
      {
        ROS_ERROR_STREAM("Failed to retrieve contact_threshold");
        return false;
      }

#if OMNI_PVD    
    std::string ovd_dir = ros::package::getPath("sim") + "/ovd";
    if (!boost::filesystem::exists(ovd_dir))
    {
      if(!boost::filesystem::create_directory(ovd_dir))
      {
        ROS_ERROR_STREAM("Failed to create Omni PVD directory");
        return false;
      }
    }
    time_t now = time(0);
    struct tm tstruct;
    char buf[80];
    tstruct = *localtime(&now);
    strftime(buf, sizeof(buf), "%Y-%m-%d.%X", &tstruct);
    std::string datetime = std::string(buf);
    std::replace(datetime.begin(), datetime.end(), ':', '_');
    gOmniPvdPath = ovd_dir + "/omni_" + datetime + ".ovd";
    ROS_INFO_STREAM("Omni PVD path: " << gOmniPvdPath);
#endif
      
      return SimInit(nh);
  }

  void SimROSInitStack(ros::NodeHandle nh)
  {
    if(rSilent)
    {
      ROS_INFO_STREAM("Silent mode enabled");
    }
    else
    {
      rSim = new SimROS(nh, gParams->loop_hz);
      rSim->pub->publish_params();
    }
  }

  void SimROSInitSilent()
  {
    rSilent = true;
  }

  void SimSetSpeedScale(float task_scale, float joint_scale)
  {
    gJointSpeedScale->reconfigure(joint_scale);
    gCoefficients->task = SimTask::eVELOCITY;
    SimComputeGains(SimTask::eVELOCITY, gParams->horizon, &gCoefficients->gain, &gCoefficients->damping);
    gCoefficients->gain *= task_scale;
  }

  void SimSetNullSpaceGain(float gain)
  {
    gCoefficients->null_gain = gain;
  }

  bool SimSetHomeNamed(std::vector<std::string> name, std::vector<double> position)
  {
    for (auto name_ : name)
    {
      if (gJointsData->find(name_) == gJointsData->end())
      {
        ROS_ERROR_STREAM("Joint '" << name_ << "' not valid to set home position.");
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
    if (position.size() != gJointsData->size())
    {
      ROS_ERROR_STREAM("Number of joint positions does not match number of joints.");
      return false;
    }
    std::vector<std::string> names;
    std::vector<double> position_;
    for (auto joint : *gJointsData)
    {
      names.push_back(joint.first);
      position_.push_back(position[joint.second.id]);
    }
    return SimSetHomeNamed(names, position_);
  }

  void SimAddObstacle(geometry_msgs::TransformStamped transform)
  {
    boost::shared_ptr<geometry_msgs::TransformStamped> transform_ptr(new geometry_msgs::TransformStamped(transform));
    SimROSObstacleCallback(transform_ptr);
  }

  void SimAddDynamicObstacle(geometry_msgs::TransformStamped transform, geometry_msgs::Vector3 velocity, float radius)
  {
    createThrow(SimROSMsgToPx(transform), PxSphereGeometry(radius), SimROSMsgToPx(velocity));
  }

  void SimSetTargetPose(geometry_msgs::TransformStamped transform)
  {
    boost::shared_ptr<geometry_msgs::TransformStamped> transform_ptr(new geometry_msgs::TransformStamped(transform));
    SimROSPoseCallback(transform_ptr);
  }

  sensor_msgs::JointState SimJointState()
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp.fromSec(gTimes->total * 1e-3);
    joint_state.name.resize(gJointPtrs->size());
    joint_state.position.resize(gJointPtrs->size());
    joint_state.velocity.resize(gJointPtrs->size());
    joint_state.effort.resize(gJointPtrs->size());
    for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      boost::apply_visitor([&](auto&& jdata) {joint_state.name[jdata->id] = jdata->name;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {rJointState.position[jdata->id] = jdata->position;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {rJointState.velocity[jdata->id] = jdata->velocity;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {rJointState.effort[jdata->id] = jdata->px_action;}, it->second);
    }
    return joint_state;
  }

  std::vector<std::string> SimJointNames()
  {
    return SimJointState().name;
  }

  // HW Controller 
  void SimArticulationPtrs(std::vector<void*>* articulation_ptrs)
  {
    articulation_ptrs->clear(); // Clear the vector to avoid appending to existing elements
    for (auto ptr : gArticulationPtrBuffer)
    {
      articulation_ptrs->push_back(static_cast<void*>(ptr));
    }
  }

  void SimApplyArticulationCache(void* articulation_ptr)
  {
    static_cast<SimArticulationData*>(articulation_ptr)->articulation->applyCache(*static_cast<SimArticulationData*>(articulation_ptr)->cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
  }

  uint8_t SimJointCacheId(void* articulation_ptr, std::string name)
  {
    return SimJointId(name) - static_cast<SimArticulationData*>(articulation_ptr)->joint_data_offset;
  }

  uint8_t SimArticulationDofs(void* articulation_ptr)
  {
    return static_cast<SimArticulationData*>(articulation_ptr)->dofs;
  }

  void SimCacheJointPosition(void* articulation_ptr, uint8_t id, float position)
  {
    static_cast<SimArticulationData*>(articulation_ptr)->cache->jointPosition[id] = position;
  }

  void SimCacheJointVelocity(void* articulation_ptr, uint8_t id, float velocity)
  {
    static_cast<SimArticulationData*>(articulation_ptr)->cache->jointVelocity[id] = velocity;
  }

  std::string SimJointName(uint8_t id)
  {
    return std::find_if(gJointPtrs->begin(), gJointPtrs->end(), [id](std::pair<std::string, boost::variant<SimJointData*, SimRevoluteJoint*>> joint) { return boost::apply_visitor([&](auto&& jdata) {return jdata->id == id;}, joint.second); })->first;
  }

  float SimJointVelocity(std::string name)
  {
    return boost::apply_visitor([&](auto&& jdata) {return jdata->velocity;}, gJointPtrs->at(name));
  }

  void SimSetJointVelocity(std::string name, float velocity)
  {
    boost::apply_visitor([&](auto&& jdata) {jdata->velocity = velocity;}, gJointPtrs->at(name));
  }

  void SimSetJointPosition(std::string name, float position)
  {
    boost::apply_visitor([&](auto&& jdata) {jdata->position = position;}, gJointPtrs->at(name));
  }

  bool SimHasJoint(std::string name)
  {
    return gJointPtrs->find(name) != gJointPtrs->end();
  }

  uint8_t SimJointId(std::string name)
  {
    return boost::apply_visitor([&](auto&& jdata) {return jdata->id;}, gJointPtrs->at(name));
  }

  uint8_t SimJointCount()
  {
    return gJointPtrs->size();
  }

  void SimSetJointLimits(std::string name, float min_position, float max_position)
  {
    boost::apply_visitor([&](auto&& jdata) {jdata->joint->setLimit(PxArticulationAxis::eTWIST, min_position, max_position);}, gJointPtrs->at(name));
  }

  bool SimStepTimed()
  {
    return gTimes->time<bool>(stepPhysics, &gTimes->total);
  }

  bool SimSimpleRevoluteJointType(std::string name)
  {
    return gJointPtrs->at(name).type() == typeid(SimRevoluteJoint*);
  }

  bool SimChainRevoluteJointType(std::string name)
  {
    return gJointPtrs->at(name).type() == typeid(SimJointData*);
  }

  void SimApplyJointPosition(std::string name)
  {
    boost::apply_visitor([&](auto&& jdata) {if(jdata->joint != nullptr) jdata->joint->setJointPosition(PxArticulationAxis::eSWING2, jdata->position);}, gJointPtrs->at(name));
  }

  void SimApplyJointVelocity(std::string name)
  {
    boost::apply_visitor([&](auto&& jdata) {if(jdata->joint != nullptr) jdata->joint->setJointVelocity(PxArticulationAxis::eSWING2, jdata->velocity);}, gJointPtrs->at(name));
  }

} // namespace sim

#if STEP_CALLBACK_INTERNAL
  void stepCallback(int count)
  {
    joint_state_c js_c;
    js_c.count = gJointsData->size();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      snprintf(js_c.name[it->second.id], 64, "%s", it->first.c_str());
      js_c.position[it->second.id] = it->second.joint->getJointPosition(PxArticulationAxis::eSWING2);
      js_c.velocity[it->second.id] = it->second.joint->getJointVelocity(PxArticulationAxis::eSWING2);
      js_c.effort[it->second.id] = 0.0f;
    }
    joint_trajectory.points[count] = js_c;
  }
#endif

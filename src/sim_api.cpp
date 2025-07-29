#include <sim/sim_api.hpp>

#include "../source/SimInit.hpp"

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

  bool SimROSInit(std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node, const float& loop_hz, const std::string& urdf_string)
  {
    gParams = new SimInitParams(loop_hz);  

    try {
        gParams->horizon = node->declare_parameter<double>("horizon");
    } catch (const rclcpp::exceptions::ParameterNotDeclaredException&) {
        RCLCPP_ERROR(node->get_logger(), "Failed to retrieve horizon");
        return false;
    }

    try {
        gParams->substeps = node->declare_parameter<int>("substeps");
    } catch (const rclcpp::exceptions::ParameterNotDeclaredException&) {
        RCLCPP_ERROR(node->get_logger(), "Failed to retrieve substeps");
        return false;
    }

    try {
        float contact_threshold = node->declare_parameter<double>("contact_threshold");
        gParams->contact_rest_offset = contact_threshold/2.f;
    } catch (const rclcpp::exceptions::ParameterNotDeclaredException&) {
        RCLCPP_ERROR(node->get_logger(), "Failed to retrieve contact_threshold");
        return false;
    }

#if OMNI_PVD    
    std::string ovd_dir = ament_index_cpp::get_package_share_directory("sim") + "/ovd";
    if (!boost::filesystem::exists(ovd_dir))
    {
      if(!boost::filesystem::create_directory(ovd_dir))
      {
        RCLCPP_ERROR(node->get_logger(), "Failed to create Omni PVD directory");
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
    RCLCPP_INFO(node_->get_logger(), "Omni PVD path: %s", gOmniPvdPath.c_str());
#endif

    if(!SimInit(node, urdf_string)) return false;
    double  scale_attachment;
    double  scale_gripper_damping;
    double  scale_gripper_compliance;

    if(node->get_parameter("control.scale_attachment", scale_attachment)){
      gGripperAttachmentScale->reconfigure(scale_attachment);

    } else {
      RCLCPP_ERROR ( node->get_logger(), "control.scale_attachment not found");
      return false;
    }

    if(node->get_parameter("control.gripper_damping", scale_gripper_damping)){
      if(node->get_parameter("control.gripper_compliance", scale_gripper_compliance)){
        gGripperDriveParams->reconfigure(std::make_pair<PxReal,PxReal>(scale_gripper_damping,scale_gripper_compliance));
      } else {
        RCLCPP_ERROR ( node->get_logger(), "control.gripper_compliance not found");
        return false;
      }
    } else {
      RCLCPP_ERROR ( node->get_logger(), "control.gripper_damping not found");
      return false;
    }

    return true;
  }

  void SimROSInitSilent()
  {
    rSilent = true;
  }

  void SimSetJointSpeedScale(float joint_scale)
  {
    gJointSpeedScale->reconfigure(joint_scale);
  }

  void SimSetTaskSpeedScale(float task_scale)
  {
    gCoefficients->task = SimTask::eVELOCITY;
    SimComputeGains(SimTask::eVELOCITY, gParams->horizon, &gCoefficients->gain, &gCoefficients->damping);
    gCoefficients->gain *= task_scale;
  }

  void SimSetGripperAttachmentScale(float scale_attachment)
  {
    gGripperAttachmentScale->reconfigure(scale_attachment);
  }

  void SimSetGripperDamping(float gripper_damping)
{
    auto param = gGripperDriveParams->get();  
    gGripperDriveParams->reconfigure(std::make_pair(gripper_damping, param.second));
}

  void SimSetGripperCompliance(float gripper_compliance)
{
    auto param = gGripperDriveParams->get();
    gGripperDriveParams->reconfigure(std::make_pair(param.first, gripper_compliance));
}

  bool SimSetHomeNamed(std::vector<std::string> name, std::vector<double> position)
  {
    for (auto name_ : name)
    {
      if (gJointsData->find(name_) == gJointsData->end())
      {
        RCLCPP_ERROR(rclcpp::get_logger("sim"), "Joint '%s' not valid to set home position.", name_.c_str());
        return false;
      }
    }
    if (name.size() != position.size())
    {
      RCLCPP_ERROR(rclcpp::get_logger("sim"), "Number of joint names and home positions do not match.");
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
      RCLCPP_ERROR(rclcpp::get_logger("sim"), "Number of joint positions does not match number of joints.");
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

  void SimAddObstacle(geometry_msgs::msg::TransformStamped transform)
  {
    auto transform_ptr = std::make_shared<geometry_msgs::msg::TransformStamped>(transform);
    SimROSObstacleCallback(transform_ptr);
  }

  void SimAddDynamicObstacle(geometry_msgs::msg::TransformStamped transform, geometry_msgs::msg::Vector3 velocity)
  {
    createThrow(SimROSMsgToPx(transform), PxSphereGeometry(0.1f), SimROSMsgToPx(velocity));
  }

  void SimSetTargetPose(geometry_msgs::msg::TransformStamped transform)
  {
    auto transform_ptr = std::make_shared<geometry_msgs::msg::TransformStamped>(transform);
    SimSetTargetPose(transform_ptr);
  }

  void SimSetTargetPose(geometry_msgs::msg::TransformStamped::SharedPtr transform_ptr)
  {
    SimROSPoseCallback(transform_ptr);
  }

  void SimSetTargetJointState(sensor_msgs::msg::JointState joint_state)
  {
    auto joint_state_ptr = std::make_shared<sensor_msgs::msg::JointState>(joint_state);
    SimSetTargetJointState(joint_state_ptr);
  }

  void SimSetTargetJointState(sensor_msgs::msg::JointState::SharedPtr joint_state_ptr)
  {
    SimROSJointStateCallback(joint_state_ptr);
  }

  sensor_msgs::msg::JointState SimJointState()
  {
    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = rclcpp::Time(gTimes->total * 1e6);
    joint_state.name.resize(gJointPtrs->size());
    joint_state.position.resize(gJointPtrs->size());
    joint_state.velocity.resize(gJointPtrs->size());
    joint_state.effort.resize(gJointPtrs->size());
    for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      boost::apply_visitor([&](auto&& jdata) {joint_state.name[jdata->id] = jdata->name;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {joint_state.position[jdata->id] = jdata->position;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {joint_state.velocity[jdata->id] = jdata->velocity;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {joint_state.effort[jdata->id] = jdata->px_action;}, it->second);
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

  bool SimJointIsActive(std::string name)
  {
    return boost::apply_visitor([&](auto&& jdata) {return jdata->joint != nullptr;}, gJointPtrs->at(name));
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

  bool SimSetJointLimits(std::map<std::string, float> current)
  {
    for (auto it : current)
    {
      if (gJointPtrs->find(it.first) == gJointPtrs->end())
      {
        RCLCPP_ERROR(rclcpp::get_logger("sim"), "Joint '%s' not valid to set joint limits.", it.first.c_str());
        return false;
      }
      if (gJointLimits->find(it.first) == gJointLimits->end()) continue;
      boost::apply_visitor([&](auto&& jdata) {jdata->joint->setLimit(PxArticulationAxis::eTWIST, gJointLimits->at(it.first).first, gJointLimits->at(it.first).second);}, gJointPtrs->at(it.first));
    }
    return true;
  }

  bool SimStepTimed()
  {
    return gTimes->time<bool>(stepPhysics, &gTimes->total);
  }

  float SimLastComputationTime()
  {
    return gTimes->total;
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

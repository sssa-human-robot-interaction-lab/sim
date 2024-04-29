#ifndef SIM_HW_CONTROLLER_HPP
#define SIM_HW_CONTROLLER_HPP

#include "sim_hw_controller.h"

namespace sim_hw_controller
{

  template <class HardwareInterface>
  SimHwController<HardwareInterface>::SimHwController()
  {
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::reset()
  {
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      sync();
      *gTargetPose = gLink->getGlobalPose();
    }
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
    }
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step()
  {
    gTimes->tic();
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      sync();
    }
    gTimes->time<void>(SimStepIk, &gTimes->ik);
    gTimes->time<void>(SimStepPhysics, &gTimes->px);
    if(!gTimes->time<bool>(SimStepOcp, &gTimes->ocp))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    };
    gTimes->toc();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync()
  {
    PxU8 id;
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      id = it->second.id - jOff;
      if(id >= 0 && id < jDofs)
      {
        gCache->jointPosition[it->second.id - jOff] = m_joint_handles[it->second.id].getPosition();
        it->second.position = m_joint_handles[it->second.id].getPosition();
      }
    }
    gArticulation->applyCache(*gCache, PxArticulationCacheFlag::ePOSITION);
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {
    if (m_initialized) return true;

    if(!sim::SimROSInit(nh, nh))
    {
      ROS_ERROR_STREAM("Failed to initialize simulation");
      return false;
    }

    m_joint_handles.resize(gJointsData->size());
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id] = hw->getHandle(it->first);
    }

    reset();

    m_sim = new sim::SimROS(nh, gParams->loop_hz);
    m_sim->pub->publish_params();

    m_initialized = true;

    return true;
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::starting(const ros::Time& time)
  {
    reset();
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::stopping(const ros::Time& time)
  {
    for(auto it = m_joint_handles.begin(); it != m_joint_handles.end(); ++it)
    {
      it->setCommand(0.0);
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    step();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id].setCommand(it->second.velocity);
    }
  }

} // namespace sim_hw_controller

#endif // SIM_HW_CONTROLLER_HPP

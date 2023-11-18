#ifndef SIM_HW_CONTROLLER_HPP
#define SIM_HW_CONTROLLER_HPP

#include "SimInit.hpp"

#include "sim_hw_controller.h"

namespace sim_hw_controller
{

  template <class HardwareInterface>
  SimHwController<HardwareInterface>::SimHwController()
  {
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync(std::vector<hardware_interface::JointHandle> m_joint_handles)
  {
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      gMap->at(it->first)->setJointPosition(PxArticulationAxis::eSWING2, m_joint_handles[gMapId->at(it->first)].getPosition());
      gMap->at(it->first)->setJointVelocity(PxArticulationAxis::eSWING2, m_joint_handles[gMapId->at(it->first)].getVelocity());
    }
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {
    if(!SimInit(nh)) return false;
    // m_joint_handles.resize(gMapId->size());
    // for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    // {
    //   m_joint_handles[it->second] = hw->getHandle(it->first);
    // }
    return true;
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::starting(const ros::Time& time)
  {
    sync(m_joint_handles);
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::stopping(const ros::Time& time)
  {
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::stopping(const ros::Time& time)
  {
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      gMap->at(it->first)->setJointVelocity(PxArticulationAxis::eSWING2, 0.f);
    }
  }

  template <>
  void SimHwController<hardware_interface::PositionJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    sync(m_joint_handles);
    stepPhysics(false);
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      m_joint_handles[it->second].setCommand(gAngles->at(it->first));
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    sync(m_joint_handles);
    stepPhysics(false);
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      m_joint_handles[it->second].setCommand(gSpeed->at(it->first));
    }
  }

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_HPP

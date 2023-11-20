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
  void SimHwController<hardware_interface::PositionJointInterface>::reset()
  {
    sync();
    for(auto it : m_joint_handles)
    {
      it.setCommand(it.getPosition());
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::reset()
  {
    sync();
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
    }
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync_()
  {
    ros::Rate rate(10);
    while(ros::ok())
    {
      sync();
      rate.sleep();
    }
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync()
  {
    gScene->lockWrite();
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      gMap->at(it->first)->setJointPosition(PxArticulationAxis::eSWING2, m_joint_handles[gMapId->at(it->first)].getPosition());
      gMap->at(it->first)->setJointVelocity(PxArticulationAxis::eSWING2, m_joint_handles[gMapId->at(it->first)].getVelocity());
    }
    gArticulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    gScene->unlockWrite();
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {
    if(!SimInit(nh)) return false;

    m_joint_handles.resize(gMapId->size());
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      m_joint_handles[it->second] = hw->getHandle(it->first);
    }

    m_reconfigure = new sim::SimROSDynamicReconfigure(nh);
    m_sub = new sim::SimROSSubscribers(nh);
    m_pub = new sim::SimROSPublishers(nh);
    m_timers = new sim::SimROSTimers(nh, m_pub);
    
    m_sim_thread = std::thread(snippetMain, 0, nullptr);
    m_sim_thread.detach();

    return true;
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::starting(const ros::Time& time)
  {
    reset();
    gScene->lockRead();
    *gTargetPose = gLink->getGlobalPose();
    gScene->unlockRead();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::stopping(const ros::Time& time)
  {
    if(!ros::ok()) 
    {
      gRunning = false;
      m_sim_thread.join();
    }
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
  void SimHwController<hardware_interface::PositionJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      m_joint_handles[it->second].setCommand(gAngles->at(it->first) + gCoefficients->hw_gain*gCoefficients->dt*(gSpeed->at(it->first) - m_joint_handles[it->second].getVelocity()));
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
    {
      m_joint_handles[it->second].setCommand(gCoefficients->hw_gain*(gAngles->at(it->first) - m_joint_handles[it->second].getPosition()) + gSpeed->at(it->first));
    }
  }

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_HPP

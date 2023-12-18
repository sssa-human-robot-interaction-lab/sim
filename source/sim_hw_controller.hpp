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
  void SimHwController<HardwareInterface>::sync(const ros::TimerEvent& event)
  {
    sync();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync()
  {
    gScene->lockWrite();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      gJoints->at(it->first)->setJointPosition(PxArticulationAxis::eSWING2, m_joint_handles[gJointsData->at(it->first).id].getPosition());
      gJoints->at(it->first)->setJointVelocity(PxArticulationAxis::eSWING2, m_joint_handles[gJointsData->at(it->first).id].getVelocity());
      gJointsData->at(it->first).position = m_joint_handles[gJointsData->at(it->first).id].getPosition();
      gJointsData->at(it->first).velocity = m_joint_handles[gJointsData->at(it->first).id].getVelocity();
      gJointsData->at(it->first).projection.constrained_position = m_joint_handles[gJointsData->at(it->first).id].getPosition();
      gJointsData->at(it->first).projection.constrained_velocity = m_joint_handles[gJointsData->at(it->first).id].getVelocity();
    }
    gArticulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    gScene->unlockWrite();
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {
    if(!SimInit(nh)) return false;

    m_joint_handles.resize(gJointsData->size());
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id] = hw->getHandle(it->first);
    }

    m_reconfigure = new sim::SimROSDynamicReconfigure(nh);
    m_sub = new sim::SimROSSubscribers(nh);
    m_pub = new sim::SimROSPublishers(nh);
    m_timers = new sim::SimROSTimers(nh, m_pub);

    float m_sync_rate;
    if(!nh.getParam("sync_rate", m_sync_rate))
    {
      ROS_ERROR_STREAM("Failed to retrieve sync_rate");
      return false;
    }

    m_sync_timer = nh.createTimer(ros::Duration(1.f/m_sync_rate), &SimHwController<HardwareInterface>::sync, this);
    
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
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id].setCommand(it->second.position);
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id].setCommand(it->second.velocity);
    }
  }

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_HPP

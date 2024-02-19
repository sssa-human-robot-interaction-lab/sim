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
    *gTargetPose = gLink->getGlobalPose();
    for(auto it : m_joint_handles)
    {
      it.setCommand(it.getPosition());
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::reset()
  {
    sync();
    *gTargetPose = gLink->getGlobalPose();
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
    }
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step(const ros::TimerEvent& event)
  {
    step();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step()
  {
    gTimes->tic();
    sync();
    gTimes->time(SimStepIk, &gTimes->ik);
    gTimes->time(SimStepPhysics, &gTimes->step);
    gTimes->time(SimStepOcp, &gTimes->ocp);
    // gTimes->time(SimStepFk, &gTimes->fk);
    gTimes->toc();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::sync()
  {
    gScene->lockWrite();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      gJoints->at(it->first)->setJointPosition(PxArticulationAxis::eSWING2, m_joint_handles[it->second.id].getPosition());
      it->second.position = m_joint_handles[gJointsData->at(it->first).id].getPosition();
    }
    gArticulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
    gScene->unlockWrite();
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {

    float m_loop_hz;
    if(!nh.getParam("loop_hz", m_loop_hz))
    {
      ROS_ERROR_STREAM("Failed to retrieve loop_hz");
      return false;
    }

    float m_horizon;
    if(!nh.getParam("horizon", m_horizon))
    {
      ROS_ERROR_STREAM("Failed to retrieve horizon");
      return false;
    }

    std::vector<int> cpus;
    if(nh.hasParam("affinity_mask"))
    {
      nh.getParam("affinity_mask", cpus);
      if(!SimScheduleCPUs(cpus))
      {
        ROS_ERROR_STREAM("Failed to set CPU affinity");
        return false;
      }
    }
    else
    {
      ROS_WARN_STREAM("No CPU affinity mask specified, simulation accuracy may be affected");
    }

    if(!SimInit(nh, m_loop_hz, m_horizon, cpus)) return false;

    m_joint_handles.resize(gJointsData->size());
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id] = hw->getHandle(it->first);
    }

    m_reconfigure = new sim::SimROSDynamicReconfigure(nh);
    m_sub = new sim::SimROSSubscribers(nh);
    m_pub = new sim::SimROSPublishers(nh);
    m_timers = new sim::SimROSTimers(nh, m_pub, m_loop_hz);

    gArticulationPtrBuffer[0]->assign();

    m_loop_timer = nh.createTimer(ros::Duration(1.f/m_loop_hz), &SimHwController<HardwareInterface>::step, this, false, false);

    return true;
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::starting(const ros::Time& time)
  {
    if(m_loop_timer.hasPending())
    {
      ROS_WARN_STREAM("Control callback still pending, cannot start controller");
      return;
    }    
    m_loop_timer.stop();
    reset();
    m_loop_timer.start();
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::stopping(const ros::Time& time)
  {
    m_loop_timer.stop();
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::stopping(const ros::Time& time)
  {
    m_loop_timer.stop();
    for(auto it = m_joint_handles.begin(); it != m_joint_handles.end(); ++it)
    {
      it->setCommand(0.0);
    }
  }

  template <>
  void SimHwController<hardware_interface::PositionJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    gScene->lockRead();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id].setCommand(it->second.position);
    }
    gScene->unlockRead();
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    gScene->lockRead();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      // m_joint_handles[it->second.id].setCommand(gCoefficients->position_ff*(it->second.position - m_joint_handles[it->second.id].getPosition()) + gCoefficients->velocity_ff*it->second.velocity);
      m_joint_handles[it->second.id].setCommand(gCoefficients->velocity_ff*it->second.velocity);
    }
    gScene->unlockRead();
  }

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_HPP

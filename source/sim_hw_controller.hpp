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
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      sync();
      *gTargetPose = gLink->getGlobalPose();
    }
    for(auto it : m_joint_handles)
    {
      it.setCommand(it.getPosition());
    }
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

#ifdef ASYNC
  #ifdef THREAD
  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::exec()
  {
    while (ros::ok())
    {
      step();
      m_rate->sleep();
    }
  }
  #else
  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step(const ros::TimerEvent& event)
  {
    step();
  }
  #endif
#endif

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step()
  {
    gTimes->tic();
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      sync();
    }
    gTimes->time(SimStepIk, &gTimes->ik);
    gTimes->time(SimStepPhysics, &gTimes->px);
    gTimes->time(SimStepOcp, &gTimes->ocp);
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

    float m_loop_hz;
    if(!nh.getParam("loop_hz", m_loop_hz))
    {
      ROS_ERROR_STREAM("Failed to retrieve loop_hz");
      return false;
    }

    m_rate = new ros::Rate(m_loop_hz);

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

#ifdef ASYNC
    reset();
  #ifdef THREAD
    m_thread = std::thread(&SimHwController::exec, this);
  #else
    m_loop_timer = nh.createTimer(ros::Duration(1.0 / m_loop_hz), &SimHwController::step, this, false, false);
  #endif
#endif

    return true;
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::starting(const ros::Time& time)
  {
#ifdef ASYNC
  #ifndef THREAD
    ROS_INFO("Stop/Starting loop timer");
    m_loop_timer.stop();
    reset();
    m_loop_timer.start();
  #endif
#endif
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::stopping(const ros::Time& time)
  {
#ifdef ASYNC
  #ifndef THREAD
    m_loop_timer.stop();
    ROS_INFO("Stopping loop timer");
  #endif
#endif
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::stopping(const ros::Time& time)
  {
#ifdef ASYNC
  #ifndef THREAD
    m_loop_timer.stop();
    ROS_INFO("Stopping loop timer");
  #endif
#endif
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
#ifndef ASYNC
    step();
#endif
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
#ifdef SWITCH_TASK
    switch (gCoefficients->task)
    {
      case SimTask::eVELOCITY:
#endif
        for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
        {
          m_joint_handles[it->second.id].setCommand(it->second.velocity);
        }
#ifdef SWITCH_TASK
        break;
      case SimTask::eACCELERATION:
        for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
        {
          it->second.velocity_cache += it->second.acceleration * period.toSec();
          m_joint_handles[it->second.id].setCommand(it->second.velocity_cache);
        }
        break;
    }
#endif
#ifndef ASYNC
    step();
#endif
  }

} // namespace sim_hw_controller

#endif // SIM_HW_CONTROLLER_HPP

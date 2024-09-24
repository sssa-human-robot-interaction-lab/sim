#ifndef SIM_HW_CONTROLLER_HPP
#define SIM_HW_CONTROLLER_HPP

#include "sim_hw_controller.h"

using namespace sim;

namespace sim_hw_controller
{

  template <class HardwareInterface>
  SimHwController<HardwareInterface>::SimHwController()
  {
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::reset()
  {
    for(auto articulation_ptr : m_articulation_ptrs)
    {
      sync(articulation_ptr);
      SimResetTarget(articulation_ptr);
    }
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
      SimSetJointVelocity(it.getName(), 0.0);
    }
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::step()
  {
    for(auto articulation_ptr : m_articulation_ptrs)
    {
      sync(articulation_ptr);
    }
    return SimStepTimed();
  }

  template<class HardwareInterface>
  void SimHwController<HardwareInterface>::sync(void *articulation_ptr)
  {
    uint8_t id;
    for(auto it = m_joint_handles.begin(); it != m_joint_handles.end(); ++it)
    {
      id = SimJointGlobalId(articulation_ptr, it->getName());
      if(id >= 0 && id < SimArticulationDofs(articulation_ptr))
      {
        SimCacheJointPosition(articulation_ptr, id, it->getPosition());
        SimSetJointPosition(it->getName(),it->getPosition());
#if SYNC_HW_VELOCITIES
        SimCacheJointVelocity(articulation_ptr, id, it->getVelocity());
        SimSetJointVelocity(it->getName(),it->getVelocity());
#else
        SimCacheJointVelocity(articulation_ptr, id, it->getVelocity());
#endif  
      }
    }
    SimApplyArticulationCache(articulation_ptr);
  }

  template <class HardwareInterface>
  bool SimHwController<HardwareInterface>::init(HardwareInterface* hw, ros::NodeHandle& nh)
  {
    if (m_articulation_ptrs.size())
    {
      return true;
    }

    if(!SimROSInit(nh, nh))
    {
      ROS_ERROR_STREAM("Failed to initialize simulation");
      return false;
    }

    SimArticulationPtrs(&m_articulation_ptrs);

    m_joint_handles.resize(SimJointCount());
    for (int i = 0; i < m_joint_handles.size(); i++)
    {
      m_joint_handles[i] = hw->getHandle(SimJointName(i));
    }

    reset();

    if(nh.hasParam("joint_limits/name") && nh.hasParam("joint_limits/min_position") && nh.hasParam("joint_limits/max_position"))
    {
      std::vector<std::string> name;
      std::vector<double> min_position;
      std::vector<double> max_position;
      nh.getParam("joint_limits/name", name);
      for (auto name_ : name)
      {
        if (!SimHasJoint(name_))
        {
          ROS_ERROR_STREAM("Joint '" << name_ << "' not found in joint limits.");
          return false;
        }
      }
      nh.getParam("joint_limits/min_position", min_position);
      nh.getParam("joint_limits/max_position", max_position);
      ROS_INFO_STREAM("Found joint limits.");
      if (name.size() != min_position.size() || name.size() != max_position.size())
      {
        ROS_ERROR_STREAM("Number of joint names and joint limits do not match.");
        return false;
      }
      for (int i = 0; i < name.size(); i++)
      {
        uint8_t id = SimJointId(name[i]);
        if(m_joint_handles[id].getPosition() < min_position[i] || m_joint_handles[id].getPosition() > max_position[i])
        {
          ROS_ERROR_STREAM("Joint '" << name[i] << "' is not within joint limits (actual: " << m_joint_handles[id].getPosition() << ")");
          return false;
        }
        SimSetJointLimits(name[i], min_position[i], max_position[i]);
      }
    }

    SimROSInitStack(nh);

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
    SimTic();
    if(!step())
    {
      stopRequest(ros::Time::now());
      SimToc();
      ROS_ERROR("Failed to step simulation, stopping robot controller.");
      return;
    }
    for (auto it = m_joint_handles.begin(); it != m_joint_handles.end(); ++it)
    {
      it->setCommand(SimJointVelocity(it->getName()));
    }
    SimToc();
  }

} // namespace sim_hw_controller

#endif // SIM_HW_CONTROLLER_HPP

#ifndef SIM_HW_CONTROLLER_HPP
#define SIM_HW_CONTROLLER_HPP

#include <sim/sim_hw_controller.h>
#include <boost/range/adaptor/filtered.hpp>

using namespace sim;

namespace sim_hw_controller
{

  template <class HardwareInterface>
  SimHwController<HardwareInterface>::SimHwController()
  {
  }

  template <>
  SimHwController<hardware_interface::VelocityJointInterface>::SimHwController()
  {
  }
  
  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::reset()
  {
    m_stop_time = ros::Time(0);
    m_stop_request = false;
    m_stop_response = false;
    m_stop_velocities.clear();

    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
    }
    for(auto articulation_ptr : m_articulation_ptrs)
    {
      sync(articulation_ptr);
    }
    for(auto joint : m_joint_handles | boost::adaptors::filtered([&](auto&& joint) {return SimSimpleRevoluteJointType(joint.getName());}))
    {
      SimSetJointPosition(joint.getName(), joint.getPosition());
    }
    
    SimReset();
    
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step(ros::Time time, ros::Duration period)
  {
    if (m_stop_request)
    {
      if (m_stop_time == ros::Time(0))
      {
        ROS_WARN("Failed to step simulation. Stopping the controller.");
        m_stop_time = time;
        for (auto it : m_joint_handles)
        {
          if(SimChainRevoluteJointType(it.getName())) m_stop_velocities.push_back(it.getVelocity());
          else m_stop_velocities.push_back(0.0);
        }
      }
      for (auto it : m_joint_handles)
      {
        SimSetJointVelocity(it.getName(), m_stop_velocities[SimJointId(it.getName())]*0.5*(1.0 + std::cos(M_PI*(time - m_stop_time).toSec()/m_stop_duration)));
      }
      m_stop_response = (time - m_stop_time).toSec() > m_stop_duration;
      return;
    }

    for(auto articulation_ptr : m_articulation_ptrs)
    {
      sync(articulation_ptr);
    }
    for (auto joint : m_joint_handles | boost::adaptors::filtered([&](auto&& joint) {return SimSimpleRevoluteJointType(joint.getName());}))
    {
      SimSetJointPosition(joint.getName(), joint.getPosition());
      SimApplyJointPosition(joint.getName());
#if SYNC_HW_VELOCITIES
      SimSetJointVelocity(joint.getName(), joint.getVelocity());
      SimApplyJointVelocity(joint.getName());
#endif
    }
    m_stop_request = !SimStepTimed();
  }

  template<class HardwareInterface>
  void SimHwController<HardwareInterface>::sync(void *articulation_ptr)
  {
    uint8_t id;
    for(auto it : m_joint_handles)
    {
      id = SimJointCacheId(articulation_ptr, it.getName());
      if(id >= 0 && id < SimArticulationDofs(articulation_ptr))
      {
        SimCacheJointPosition(articulation_ptr, id, it.getPosition());
        SimSetJointPosition(it.getName(),it.getPosition());
#if SYNC_HW_VELOCITIES
        SimCacheJointVelocity(articulation_ptr, id, it.getVelocity());
        SimSetJointVelocity(it.getName(),it.getVelocity());
#else
        SimCacheJointVelocity(articulation_ptr, id, it.getVelocity());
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

    if(nh.hasParam("stop_duration"))
    {
      nh.getParam("stop_duration", m_stop_duration);
    }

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
      uint8_t id;
      for (int i = 0; i < name.size(); i++)
      {
        id = SimJointId(name[i]);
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
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
    }
  }

  template <>
  void SimHwController<hardware_interface::VelocityJointInterface>::update(const ros::Time& time, const ros::Duration& period)
  {
    step(time, period);
    for (auto it : m_joint_handles)
    {
      it.setCommand(SimJointVelocity(it.getName()));
    }
    if(m_stop_response) stopRequest(time);
  }

} // namespace sim_hw_controller

#endif // SIM_HW_CONTROLLER_HPP

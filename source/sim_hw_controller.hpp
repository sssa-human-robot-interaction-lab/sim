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
    gContacts->clear();
    for(auto articulation_ptr : gArticulationPtrBuffer)
    {
      sync(articulation_ptr);
      *articulation_ptr->target_pose = articulation_ptr->effector->getGlobalPose();
#if USE_POSE_DELTA
      articulation_ptr->reset_fixed_frame_transform();
#endif
    }
    for(auto it : m_joint_handles)
    {
      it.setCommand(0.0);
      gJointsData->at(it.getName()).velocity = 0.f;
    }
  }

  template <class HardwareInterface>
  void SimHwController<HardwareInterface>::step()
  {
    gTimes->tic();
    for(auto articulation_ptr : gArticulationPtrBuffer)
    {
      sync(articulation_ptr);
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
  void SimHwController<HardwareInterface>::sync(SimArticulationData* articulation_ptr)
  {
    PxU8 id;
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      id = it->second.id - articulation_ptr->joint_data_offset;
      if(id >= 0 && id < articulation_ptr->dofs)
      
      {
        articulation_ptr->cache->jointPosition[it->second.id - articulation_ptr->joint_data_offset] = m_joint_handles[it->second.id].getPosition();
        it->second.position = m_joint_handles[it->second.id].getPosition();
#if SYNC_HW_VELOCITIES
        articulation_ptr->cache->jointVelocity[it->second.id - articulation_ptr->joint_data_offset] = m_joint_handles[it->second.id].getVelocity();
        it->second.velocity = m_joint_handles[it->second.id].getVelocity();
#else
        articulation_ptr->cache->jointVelocity[it->second.id - articulation_ptr->joint_data_offset] = it->second.velocity;
#endif  
      }
    }
    articulation_ptr->articulation->applyCache(*articulation_ptr->cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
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

    if(nh.hasParam("joint_limits/name") && nh.hasParam("joint_limits/min_position") && nh.hasParam("joint_limits/max_position"))
    {
      std::vector<std::string> name;
      std::vector<double> min_position;
      std::vector<double> max_position;
      nh.getParam("joint_limits/name", name);
      for (auto name_ : name)
      {
        if (gJointsData->find(name_) == gJointsData->end())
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
        if(m_joint_handles[gJointsData->at(name[i]).id].getPosition() < min_position[i] || m_joint_handles[gJointsData->at(name[i]).id].getPosition() > max_position[i])
        {
          ROS_ERROR_STREAM("Joint '" << name[i] << "' is not within joint limits (actual: " << m_joint_handles[gJointsData->at(name[i]).id].getPosition() << ")");
          return false;
        }
        gJointsData->at(name[i]).joint->setLimit(PxArticulationAxis::eSWING2, min_position[i], max_position[i]);
      }
    }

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
    if(gContacts->size() > 0)
    {
      stopRequest(ros::Time::now());
      ROS_ERROR("Failed to find contact-free configuration, stopping robot controller.");
      return;
    }
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      m_joint_handles[it->second.id].setCommand(it->second.velocity);
    }
  }

} // namespace sim_hw_controller

#endif // SIM_HW_CONTROLLER_HPP

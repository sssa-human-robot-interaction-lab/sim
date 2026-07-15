// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#include "sim/sim_hw_controller.hpp"

#include <memory>
#include <string>
#include <vector>

using namespace sim;

namespace sim_hw_controller
{

SimHwController::SimHwController() : controller_interface::ControllerInterface()
{
}

controller_interface::InterfaceConfiguration 
SimHwController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto & joint_name : joint_names_) {
    if (SimSimpleRevoluteJointType(joint_name)) {
      config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    }
    else if (SimChainRevoluteJointType(joint_name)) {
      config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
    }
    else {
      RCLCPP_ERROR(get_node()->get_logger(), "Unmodelled joint: %s", joint_name.c_str());
    }
  }
  
  return config;
}

controller_interface::InterfaceConfiguration 
SimHwController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto & joint_name : joint_names_) {
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint_name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  
  return config;
}

bool SimHwController::reset()
{
  m_stop_time = rclcpp::Time(0, 0, RCL_STEADY_TIME);
  m_stop_request = false;
  m_stop_response = false;
  m_stop_velocities.clear();

  for (const auto & interface : velocity_command_interfaces_)
  {
    if(!interface.get().set_value(0.0))
    {
      RCLCPP_FATAL(get_node()->get_logger(), "Failed to reset velocity command interface");
      return false;
    }
  }
  
  for (auto articulation_ptr : m_articulation_ptrs)
  {
    sync(articulation_ptr);
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (SimSimpleRevoluteJointType(joint_names_[i])) {
      auto position_value = position_state_interfaces_[i].get().get_optional();
      SimSetJointPosition(joint_names_[i], position_value.value());
    }
  }
  
  SimReset();

  return true;
}

void SimHwController::step(rclcpp::Time time, rclcpp::Duration period)
{
  if (m_stop_request)
  {
    if (m_stop_time.nanoseconds() == 0)
    {
      RCLCPP_WARN(get_node()->get_logger(), "Failed to step simulation. Stopping the controller.");
      m_stop_time = time;
      m_stop_velocities.resize(num_joints_);
      for (size_t i = 0; i < num_joints_; ++i)
      {
        if (SimChainRevoluteJointType(joint_names_[i])) {
          auto velocity_value = velocity_state_interfaces_[i].get().get_optional();
          m_stop_velocities[i] = velocity_value.value();
        } else {
          m_stop_velocities[i] = 0.0;
        }
      }
    }

    for (size_t i = 0; i < num_joints_; ++i)
    {
      if (SimChainRevoluteJointType(joint_names_[i]))
      {
        // Gradually reduce the velocity to zero
        SimSetJointVelocity(
          joint_names_[i], 
          m_stop_velocities[SimJointId(joint_names_[i])] * 0.5 * (1.0 + std::cos(M_PI * (time - m_stop_time).seconds() / m_stop_duration)));
      }
      else
      {
        SimSetJointVelocity(joint_names_[i], 0.0);  // Stop integrating positions for position interfaces
      }
    }
    
    m_stop_response = (time - m_stop_time).seconds() > m_stop_duration;
    return;
  }

  for (auto articulation_ptr : m_articulation_ptrs)
  {
    sync(articulation_ptr);
  }

  for (size_t i = 0; i < num_joints_; ++i)
  {
    if (SimSimpleRevoluteJointType(joint_names_[i])) {
      auto position_value = position_state_interfaces_[i].get().get_optional();
      SimSetJointPosition(joint_names_[i], position_value.value());
#if SYNC_HW_VELOCITIES
      auto velocity_value = velocity_state_interfaces_[i].get().get_optional();
      SimSetJointVelocity(joint_names_[i], velocity_value.value());
#endif
    }
  }

  for (const auto & interface : position_command_interfaces_)
  {
    auto position_value = interface.get().get_optional();
    auto sim_position = (double)SimJointPosition(interface.get().get_prefix_name());
    interface.get().set_value(std::clamp(position_value.value(), 
      sim_position - 0.025,
      sim_position + 0.025));
  }
  
  m_stop_request = !SimStepTimed();

  m_computation_time_msg->data = SimLastComputationTime();
  m_computation_time_pub->publish(*m_computation_time_msg);
  target_joint_state_publisher->publish(SimJointState());

}

void SimHwController::sync(void *articulation_ptr)
{
  uint8_t id;
  for (size_t i = 0; i < num_joints_; ++i)
  {
    id = SimJointCacheId(articulation_ptr, joint_names_[i]);
    if (id >= 0 && id < SimArticulationDofs(articulation_ptr))
    {
      auto position_value = position_state_interfaces_[i].get().get_optional();
      SimCacheJointPosition(articulation_ptr, id, position_value.value());
      SimSetJointPosition(joint_names_[i], position_value.value());

      auto velocity_value = velocity_state_interfaces_[i].get().get_optional();
#if SYNC_HW_VELOCITIES
      SimCacheJointVelocity(articulation_ptr, id, velocity_value.value());
      SimSetJointVelocity(joint_names_[i], velocity_value.value());
#else
      SimCacheJointVelocity(articulation_ptr, id, velocity_value.value());
#endif
    }
  }
  SimApplyArticulationCache(articulation_ptr);
}

controller_interface::CallbackReturn SimHwController::on_init()
{
  get_node()->declare_parameter<std::string>("fixed_frame","");
  get_node()->declare_parameter<std::string>("end_effector","");
  get_node()->declare_parameter<std::string>("root_frame","");

  param_update = std::make_shared<SimParamDynamicUpdate>(get_node());

  try
  {
    if (!SimROSInit(get_node(), (float)get_update_rate(), get_robot_description()))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize simulation");
      return controller_interface::CallbackReturn::ERROR;
    }

    SimArticulationPtrs(&m_articulation_ptrs);

    for (size_t i = 0; i < SimJointCount(); i++)
    {
      joint_names_.push_back(SimJointName(i));
      if(!SimJointIsActive(joint_names_.back())) joint_names_.pop_back();
    }

    joint_names_.shrink_to_fit();
    num_joints_ = joint_names_.size();
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SimHwController::on_configure(
  const rclcpp_lifecycle::State &)
{
  get_node()->declare_parameter<double>("stop_duration", 0.5);
  get_node()->get_parameter("stop_duration", m_stop_duration);

  // Create subscription for target pose
  m_target_pose_sub = get_node()->create_subscription<geometry_msgs::msg::TransformStamped>(
    "target_pose", 10,
    [this](const geometry_msgs::msg::TransformStamped::SharedPtr msg) {
      SimSetTargetPose(msg);
    });

  // Initialize TF management
#if TF_SUBGROUPS
   RCLCPP_INFO(get_node()->get_logger(), "Initializing TF management for subgroups");
   sim_ros_tf_timer = std::make_unique<SimROSTfTimer>(get_node(), 100.0f);
#else
  // Create subscription for target joint state (gripper)
  m_target_joint_state_sub = get_node()->create_subscription<sensor_msgs::msg::JointState>(
    "target_joint_states", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      SimSetTargetJointState(msg);
    });
#endif
  target_joint_state_publisher = get_node()->create_publisher<sensor_msgs::msg::JointState>(
    "processed_joint_states", 10);
  // Create publisher for computation time
  m_computation_time_pub = get_node()->create_publisher<std_msgs::msg::Float32>(
    "computation_time", 10);
  m_computation_time_msg = std::make_shared<std_msgs::msg::Float32>();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SimHwController::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Initialize interfaces
  // Get velocity command interfaces
  velocity_command_interfaces_.reserve(num_joints_);
  for (const auto & joint : joint_names_) {
    auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
      [&joint](const auto & interface) {
        return interface.get_name() == joint + "/" + hardware_interface::HW_IF_VELOCITY;
      });
    if (it != command_interfaces_.end()) {
      velocity_command_interfaces_.push_back(*it);
    }
  }

#if !TF_SUBGROUPS
  // Get position command interfaces
  position_command_interfaces_.reserve(num_joints_ - velocity_command_interfaces_.size());
  for (const auto & joint : joint_names_) {
    auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
      [&joint, &velocity_command_interfaces = velocity_command_interfaces_](const auto & interface) {
        return interface.get_name() == joint + "/" + hardware_interface::HW_IF_POSITION 
               && std::find_if(velocity_command_interfaces.begin(), velocity_command_interfaces.end(),
                 [&interface](const auto & cmd_interface) {
                   return cmd_interface.get().get_name() == interface.get_name();
                 }) == velocity_command_interfaces.end();
      });
    if (it != command_interfaces_.end()) {
      position_command_interfaces_.push_back(*it);
    }
  }
#endif

  // Get state interfaces
  position_state_interfaces_.reserve(num_joints_);
  velocity_state_interfaces_.reserve(num_joints_);
  for (const auto & joint : joint_names_) {
    position_state_interfaces_.push_back(
      *std::find_if(state_interfaces_.begin(), state_interfaces_.end(), 
        [&joint](const auto & interface) {
          return interface.get_name() == joint + "/" + hardware_interface::HW_IF_POSITION;
        }));
    velocity_state_interfaces_.push_back(
      *std::find_if(state_interfaces_.begin(), state_interfaces_.end(), 
        [&joint](const auto & interface) {
          return interface.get_name() == joint + "/" + hardware_interface::HW_IF_VELOCITY;
        }));
  }

  // Set joint limits
  std::map<std::string, float> current;
  for (size_t i = 0; i < num_joints_; ++i) {
    auto position_value = position_state_interfaces_[i].get().get_optional();
    current[joint_names_[i]] = position_value.value();
  }
  if(!SimSetJointLimits(current)) {
    return controller_interface::CallbackReturn::ERROR;
  }

  reset();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SimHwController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  velocity_command_interfaces_.clear();
  position_command_interfaces_.clear();
  position_state_interfaces_.clear();
  velocity_state_interfaces_.clear();
  
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type SimHwController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  step(time, period);

  for (const auto & interface : velocity_command_interfaces_)
  {
    if (!interface.get().set_value((double)SimJointVelocity(interface.get().get_prefix_name())))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to set velocity command interface: %s", interface.get().get_name().c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  for (const auto & interface : position_command_interfaces_)
  {
    auto position_value = interface.get().get_optional();
    if (!interface.get().set_value(position_value.value() + (double)SimJointVelocity(interface.get().get_prefix_name()) * period.seconds()))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to set position command interface: %s", interface.get().get_name().c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  if(m_stop_response) {
    RCLCPP_INFO(get_node()->get_logger(), "Stopping the controller.");
    return controller_interface::return_type::ERROR;
  }

  return controller_interface::return_type::OK;
}

}  // namespace sim_hw_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  sim_hw_controller::SimHwController, controller_interface::ControllerInterface)

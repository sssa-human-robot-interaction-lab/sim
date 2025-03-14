#ifndef SIM_HW_CONTROLLER_HPP_
#define SIM_HW_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include <std_msgs/msg/float32.hpp>

#include <sim/sim_api.hpp>

namespace sim_hw_controller
{

class SimHwController : public controller_interface::ControllerInterface
{
public:
  SimHwController();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

protected:
  bool reset();
  void sync(void* articulation_ptr);
  void step(rclcpp::Time time, rclcpp::Duration period);

  // Command interfaces
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> 
    velocity_command_interfaces_;

  // State interfaces  
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
    position_state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> 
    velocity_state_interfaces_;

  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr m_target_pose_sub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr m_target_joint_state_sub;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr m_computation_time_pub;
  std_msgs::msg::Float32::SharedPtr m_computation_time_msg;

  std::vector<std::string> joint_names_;
  size_t num_joints_;

  std::vector<void*> m_articulation_ptrs;

  rclcpp::Time m_stop_time{0, 0, RCL_STEADY_TIME};
  double m_stop_duration = 0.5;
  bool m_stop_request = false;
  bool m_stop_response = false;
  std::vector<double> m_stop_velocities;
};

}  // namespace sim_hw_controller

#endif  // SIM_HW_CONTROLLER_HPP_

#ifndef SIM_HW_CONTROLLER_HPP_
#define SIM_HW_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <rcl_interfaces/msg/set_parameters_result.hpp>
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

class SimParamDynamicUpdate {
public:
  SimParamDynamicUpdate(std::shared_ptr<rclcpp::Node> node)
    : node_(node)
  {
    using std::placeholders::_1;

    callback_handle_ = node_->add_on_set_parameters_callback(
      std::bind(&SimParamDynamicUpdate::onParamChange, this, _1)
    );
  }

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;

  rcl_interfaces::msg::SetParametersResult onParamChange(const std::vector<rclcpp::Parameter> &params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    std::unordered_map<std::string, double> param_map;
    for (const auto &param : params) {
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        param_map[param.get_name()] = param.as_double();
      }
    }

    if (param_map.count("task_scale")) {
      SimSetTaskSpeedScale(param_map["task_scale"]);
      RCLCPP_INFO(node_->get_logger(), "Updated task_scale to %.3f", param_map["task_scale"]);
    }

    if (param_map.count("scale_attachment")) {
      SimSetGripperAttachmentScale(param_map["scale_attachment"]);
      RCLCPP_INFO(node_->get_logger(), "Updated scale_attachment to %.3f", param_map["scale_attachment"]);
    }

    if (param_map.count("gripper_damping")) {
      SimSetGripperDamping(param_map["gripper_damping"]);
      RCLCPP_INFO(node_->get_logger(), "Updated gripper_damping to %.3f", param_map["gripper_damping"]);
    }

    if (param_map.count("gripper_compliance")) {
      SimSetGripperCompliance(param_map["gripper_compliance"]);
      RCLCPP_INFO(node_->get_logger(), "Updated gripper_compliance to %.3f", param_map["gripper_compliance"]);
    }

    if (param_map.count("joint_scale")) {
      SimSetJointSpeedScale(param_map["joint_scale"]);
      RCLCPP_INFO(node_->get_logger(), "Updated joint_scale to %.3f", param_map["joint_scale"]);
    }

    return result;
  }
};


}  // namespace sim_hw_controller

#endif  // SIM_HW_CONTROLLER_HPP_

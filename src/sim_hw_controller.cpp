#include <pluginlib/class_list_macros.h>

#include "../source/sim_hw_controller.h"
#include "../source/sim_hw_controller.hpp"

namespace position_controllers
{
  typedef sim_hw_controller::SimHwController<
    hardware_interface::PositionJointInterface> SimHwController;
}

namespace velocity_controllers
{
  typedef sim_hw_controller::SimHwController<
    hardware_interface::VelocityJointInterface> SimHwController;
}

PLUGINLIB_EXPORT_CLASS(position_controllers::SimHwController, controller_interface::ControllerBase)
PLUGINLIB_EXPORT_CLASS(velocity_controllers::SimHwController, controller_interface::ControllerBase)

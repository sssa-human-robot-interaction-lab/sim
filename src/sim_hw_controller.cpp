#include <pluginlib/class_list_macros.h>

#include "../source/sim_hw_controller.h"
#include "../source/sim_hw_controller.hpp"

namespace velocity_controllers
{
  typedef sim_hw_controller::SimHwController<
    hardware_interface::VelocityJointInterface> SimHwController;
}

PLUGINLIB_EXPORT_CLASS(velocity_controllers::SimHwController, controller_interface::ControllerBase)

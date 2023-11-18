#ifndef SIM_HW_CONTROLLER_H
#define SIM_HW_CONTROLLER_H

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>

namespace sim_hw_controller
{

  template <class HardwareInterface>
  class SimHwController : public controller_interface::Controller<HardwareInterface>
  {
    public:
      
      SimHwController();
      ~SimHwController() = default;

      bool init(HardwareInterface* hw, ros::NodeHandle& nh);

      void starting(const ros::Time& time);

      void stopping(const ros::Time& time);

      void update(const ros::Time& time, const ros::Duration& period);

    protected:

      void sync(std::vector<hardware_interface::JointHandle> m_joint_handles);

      std::vector<hardware_interface::JointHandle> m_joint_handles;

  };

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_H

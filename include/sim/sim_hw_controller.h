#ifndef SIM_HW_CONTROLLER_H
#define SIM_HW_CONTROLLER_H

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>

#include <sim/sim_api.h>

namespace sim_hw_controller
{

  template <class HardwareInterface>
  class SimHwController : public controller_interface::Controller<HardwareInterface>
  {
    public:
      
      SimHwController();
      virtual ~SimHwController() = default;

      virtual bool init(HardwareInterface* hw, ros::NodeHandle& nh);

      virtual void starting(const ros::Time& time);

      virtual void stopping(const ros::Time& time);

      virtual void update(const ros::Time& time, const ros::Duration& period);

    protected:

      virtual void reset();
      
      virtual void sync(void* articulation_ptr);
      
      virtual void step(ros::Time time, ros::Duration period);

      std::vector<hardware_interface::JointHandle> m_joint_handles;

      std::vector<void*> m_articulation_ptrs;

      ros::Time m_stop_time = ros::Time(0);

      float m_stop_duration = 0.5;

      float m_stop_request = false;

      float m_stop_response = false;

      std::vector<float> m_stop_velocities;
  };

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_H

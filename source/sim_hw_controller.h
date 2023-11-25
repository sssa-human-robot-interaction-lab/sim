#ifndef SIM_HW_CONTROLLER_H
#define SIM_HW_CONTROLLER_H

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>

#include <thread>

#include "SimInit.hpp"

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

      virtual void sync();
      virtual void sync(const ros::TimerEvent& event);

      std::vector<hardware_interface::JointHandle> m_joint_handles;
      
      std::thread m_sim_thread;

      sim::SimROSDynamicReconfigure* m_reconfigure;
      sim::SimROSSubscribers* m_sub;
      sim::SimROSPublishers* m_pub;
      sim::SimROSTimers* m_timers;

      ros::Timer m_sync_timer;

  };

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_H

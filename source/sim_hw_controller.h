#ifndef SIM_HW_CONTROLLER_H
#define SIM_HW_CONTROLLER_H

#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>

#include "SimAPI.h"

#define ASYNC

// #define THREAD

#ifdef THREAD
  #include <thread>
#endif

#define SWITCH_TASK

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
      
      virtual void step();

      std::vector<hardware_interface::JointHandle> m_joint_handles;
      
      sim::SimROSDynamicReconfigure* m_reconfigure;
      sim::SimROSSubscribers* m_sub;
      sim::SimROSPublishers* m_pub;
      sim::SimROSTimers* m_timers;

      ros::Rate* m_rate;

#ifdef ASYNC

  #ifdef THREAD
      virtual void exec();
      std::thread m_thread;
  #else
      virtual void step(const ros::TimerEvent& event);
      ros::Timer m_loop_timer;
  #endif

#endif
      
  };

} // namespace sim_hw_controller
 
#endif // SIM_HW_CONTROLLER_H

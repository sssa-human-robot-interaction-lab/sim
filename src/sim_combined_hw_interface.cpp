#include <ros/ros.h>
#include <controller_manager/controller_manager.h>
#include <combined_robot_hw/combined_robot_hw.h>

#include "../source/SimROSRate.hpp"

#include <sched.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "sim_combined_hw");

  ros::AsyncSpinner spinner(4);
  spinner.start();

  ros::NodeHandle nh;
  combined_robot_hw::CombinedRobotHW hw;
  bool init_success = hw.init(nh, nh);

  if (!init_success)
  {
    ROS_ERROR("Failed to initialize the hardware interface");
    return 1;
  }
  
  controller_manager::ControllerManager cm(&hw, nh);

  if (!nh.hasParam("hardware_control_loop/loop_hz"))
  {
    ROS_ERROR("Could not find 'hardware_control_loop/loop_hz' parameter on the parameter server");
    return 1;
  }

  double loop_hz;
  nh.getParam("hardware_control_loop/loop_hz", loop_hz);

  ros::Duration period(1.0 / loop_hz);
  
  sim::SimROSRate rate(loop_hz, 1.f);

  cpu_set_t mask;
  CPU_ZERO(&mask);
  CPU_SET(0, &mask);
  int result = sched_setaffinity(0, sizeof(mask), &mask);
  if (result != 0) ROS_ERROR_STREAM("Failed to set process affinity.");

  rate.start();

  while (ros::ok())
  {
    hw.read(ros::Time::now(), period);
    cm.update(ros::Time::now(), period);
    hw.write(ros::Time::now(), period);
    
    rate.sleep();
  }
}


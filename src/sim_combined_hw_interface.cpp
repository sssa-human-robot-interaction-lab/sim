#include <ros/ros.h>
#include <controller_manager/controller_manager.h>
#include <combined_robot_hw/combined_robot_hw.h>

void nsleep(struct timespec* deadline, unsigned int nsec)
{
#define NANO 1000000000
  deadline->tv_nsec += nsec;
  if(deadline->tv_nsec >= NANO) 
  {
      deadline->tv_nsec -= NANO;
      deadline->tv_sec++;
  }
  clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ur_combined_hw");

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

  struct timespec deadline;
  clock_gettime(CLOCK_MONOTONIC, &deadline);

  while (ros::ok())
  {
    hw.read(ros::Time::now(), period);
    cm.update(ros::Time::now(), period);
    hw.write(ros::Time::now(), period);
    
    nsleep(&deadline, period.toNSec());
  }
}


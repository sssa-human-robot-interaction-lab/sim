// #define RENDER_SNIPPET

#include <thread>
#include <sched.h>

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;

  cpu_set_t cpu_set;
  CPU_ZERO(&cpu_set);
  CPU_SET(0, &cpu_set);
  CPU_SET(1, &cpu_set);

  if (sched_setaffinity(getpid(), sizeof(cpu_set_t), &cpu_set) == -1) {
      ROS_WARN("Could not set CPU affinity for simulation");
  }

  int loop_hz = 100;
  if(nh.hasParam("loop_hz"))
  {
    nh.getParam("loop_hz", loop_hz);
  }

  SimInit(nh, loop_hz);

  sim::SimROSDynamicReconfigure reconfigure(nh);
  sim::SimROSSubscribers sub(nh);
  sim::SimROSPublishers pub(nh);
  sim::SimROSTimers timers(nh, &pub);

  ros::AsyncSpinner spinner(4);
  spinner.start();

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    gTimes->time(stepPhysics, &gTimes->total);
    rate.sleep();
  }

  return 0;

}

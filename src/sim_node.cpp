// #define RENDER_SNIPPET

#include <thread>
#include <sched.h>

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{
  cpu_set_t cpu_set;
  CPU_ZERO(&cpu_set);

  // Set the affinity to CPU 0 and 1
  CPU_SET(0, &cpu_set);
  CPU_SET(1, &cpu_set);

  // Set the affinity mask for the current thread
  if (sched_setaffinity(0, sizeof(cpu_set_t), &cpu_set) == -1) {
      std::cerr << "Error setting CPU affinity for the current thread." << std::endl;
  } else {
      std::cout << "CPU affinity set successfully for the current thread." << std::endl;
  }

  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;

  SimInit(nh);

  sim::SimROSDynamicReconfigure reconfigure(nh);
  sim::SimROSSubscribers sub(nh);
  sim::SimROSPublishers pub(nh);
  sim::SimROSTimers timers(nh, &pub);

  ros::AsyncSpinner spinner(1);
  spinner.start();

  int loop_hz = 200;
  if(nh.hasParam("loop_hz"))
  {
    nh.getParam("loop_hz", loop_hz);
  }

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    gTimes->time(stepPhysics, &gTimes->total);
    rate.sleep();
  }

  return 0;

}

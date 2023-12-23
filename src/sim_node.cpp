// #define RENDER_SNIPPET

#include <thread>

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{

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

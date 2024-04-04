// #define RENDER_SNIPPET

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  int loop_hz = 60;
  if(nh_private.hasParam("loop_hz"))
  {
    nh_private.getParam("loop_hz", loop_hz);
  }

  float horizon = 0.2f;
  if(nh_private.hasParam("horizon"))
  {
    nh_private.getParam("horizon", horizon);
  }

  if(!SimInit(nh, loop_hz, horizon))
  {
    ROS_ERROR_STREAM("Failed to initialize simulation");
    return -1;
  }

  sim::SimROSDynamicReconfigure reconfigure(nh);
  sim::SimROSSubscribers sub(nh);
  sim::SimROSPublishers pub(nh);
  sim::SimROSTimers timers(nh, &pub, loop_hz);

  ros::AsyncSpinner spinner(2);
  spinner.start();

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    gTimes->time(stepPhysics, &gTimes->total);
    rate.sleep();
  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

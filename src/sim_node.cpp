// #define RENDER_SNIPPET

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  int loop_hz = 100;
  if(nh_private.hasParam("loop_hz"))
  {
    nh_private.getParam("loop_hz", loop_hz);
  }

  float horizon = 0.2f;
  if(nh_private.hasParam("horizon"))
  {
    nh_private.getParam("horizon", horizon);
  }

  std::vector<int> cpus;
  if(nh_private.hasParam("affinity_mask"))
  {
    std::string cpus_string;
    nh_private.getParam("affinity_mask", cpus_string);
    cpus = SimParseArgList<int>(cpus_string);
    if(!SimScheduleCPUs(cpus))
    {
      ROS_ERROR_STREAM("Failed to set CPU affinity");
      return -1;
    }
  }
  else
  {
    ROS_WARN_STREAM("No CPU affinity mask specified, simulation accuracy may be affected");
  }

  if(!SimInit(nh, loop_hz, horizon, cpus))
  {
    ROS_ERROR_STREAM("Failed to initialize simulation");
    return -1;
  }

  sim::SimROSDynamicReconfigure reconfigure(nh);
  sim::SimROSSubscribers sub(nh);
  sim::SimROSPublishers pub(nh);
  sim::SimROSTimers timers(nh, &pub, loop_hz);

  ros::AsyncSpinner spinner(4);
  spinner.start();

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    gTimes->time(stepPhysics, &gTimes->total);
    rate.sleep();
  }

  cleanupPhysics();

  return 0;

}

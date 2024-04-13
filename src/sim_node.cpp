// #define RENDER_SNIPPET

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  int loop_hz = 125;
  if(!sim::SimROSInit(nh, &loop_hz, nh_private))
  {
    ROS_ERROR_STREAM("Failed to initialize simulation");
    return -1;
  }

  sim::SimROS sim_ros(nh, loop_hz);

  ros::AsyncSpinner spinner(2);
  spinner.start();

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }
    rate.sleep();
  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

#include "../source/SimAPI.h"

#define NANO 1000000000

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

  unsigned int nsec = NANO/loop_hz;
  timespec ts = {0, nsec};
  while (ros::ok())
  {
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }
    ts.tv_nsec = nsec - gTimes->total*NANO;
    clock_nanosleep(CLOCK_REALTIME_COARSE, 0, &ts, NULL);
  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

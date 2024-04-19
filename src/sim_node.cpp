#include "../source/SimAPI.h"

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

  struct timespec deadline;
  clock_gettime(CLOCK_MONOTONIC, &deadline);

  unsigned int nsec = NANO/loop_hz;

  while (ros::ok())
  {
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }

    nsleep(&deadline, nsec);

    ROS_DEBUG_STREAM("Loop time: " << gTimes->total << "ms");
  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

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

  if(!sim::SimROSInit(nh,nh_private))
  {
    ROS_ERROR_STREAM("Failed to initialize simulation");
    return -1;
  }

  if(nh.hasParam("home"))
  {
    std::vector<std::string> name;
    std::vector<double> position;
    nh.getParam("home/name", name);
    for (auto name_ : name)
    {
      if (gJointsData->find(name_) == gJointsData->end())
      {
        ROS_ERROR_STREAM("Joint '" << name_ << "' not found.");
        return -1;
      }
    }
    nh.getParam("home/position", position);
    if (name.size() != position.size())
    {
      ROS_ERROR_STREAM("Number of names and positions do not match.");
      return -1;
    }
    for (int i = 0; i < name.size(); i++)
    {
      gJointsData->at(name[i]).position_ptr = new PxReal(position[i]);
    }
    sim::SimStepFk();
    ROS_INFO_STREAM("Found home position.");
  }

  sim::SimROS sim_ros(nh, gParams->loop_hz);
  sim_ros.pub->publish_params();

  ros::AsyncSpinner spinner(2);
  spinner.start();

  struct timespec deadline;
  clock_gettime(CLOCK_MONOTONIC, &deadline);

  unsigned int nsec = NANO/gParams->loop_hz;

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

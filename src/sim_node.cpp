#include "../source/SimAPI.h"

#include "../source/sim_utils.hpp"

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

  if(nh.hasParam("home/name") && nh.hasParam("home/position"))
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
    ROS_INFO_STREAM("Found home position.");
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
  }

  sim::SimROS sim_ros(nh, gParams->loop_hz);
  sim_ros.pub->publish_params();

  ros::AsyncSpinner spinner(2);
  spinner.start();

  struct timespec deadline;
  clock_gettime(CLOCK_MONOTONIC, &deadline);

  unsigned int nsec = NANO/gParams->loop_hz;
  unsigned int nsec_busy_wait = 0.5f*MICRO; // 0.5 ms

  ROS_DEBUG("Sleep time: %d ns (busy wait: %d ns)", nsec, nsec_busy_wait);

  std::chrono::high_resolution_clock::time_point start;

  while (ros::ok())
  {
    start = std::chrono::high_resolution_clock::now();
    
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }

    nsleep(&deadline, nsec, nsec_busy_wait);

    ROS_DEBUG_STREAM("Loop time: " << std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start).count()/1000.f << " ms");

  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

#include "../source/SimAPI.h"

#include <sched.h>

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
        ROS_ERROR_STREAM("Joint '" << name_ << "' not found in home position.");
        return -1;
      }
    }
    nh.getParam("home/position", position);
    ROS_INFO_STREAM("Found home position.");
    if (name.size() != position.size())
    {
      ROS_ERROR_STREAM("Number of joint names and home positions do not match.");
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

  sim::SimROSRate rate(gParams->loop_hz, 1.f);

  ROS_INFO("Sleep time: %ld ns (busy wait: %ld ns)", rate.nsec.toNSec(), rate.nsec_busy_wait.toNSec());

  std::chrono::high_resolution_clock::time_point start;

  cpu_set_t mask;
  CPU_ZERO(&mask);
  CPU_SET(0, &mask);
  int result = sched_setaffinity(0, sizeof(mask), &mask);
  if (result != 0) ROS_WARN_STREAM("Failed to set process affinity.");

  start = std::chrono::high_resolution_clock::now();
  
  rate.start();

  while (ros::ok())
  {
    
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }

    rate.sleep();

    ROS_DEBUG_STREAM("Loop time: " << std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start).count()/1000.f << " ms");

    start = std::chrono::high_resolution_clock::now();
  
  }

  spinner.stop();
  cleanupPhysics();

  return 0;

}

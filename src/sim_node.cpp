#include <sched.h>
#include <sim/SimAPI.h>
#include "../source/SimROSRate.hpp"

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
  sim::SimROSInitParams(nh);

  if(nh.hasParam("home/name") && nh.hasParam("home/position"))
  {
    std::vector<std::string> name;
    std::vector<double> position;
    nh.getParam("home/name", name);
    nh.getParam("home/position", position);
    ROS_INFO_STREAM("Found home position.");
    if(!sim::SimSetHome(name, position))
    {
      ROS_ERROR_STREAM("Failed to set home position.");
      return -1;
    }
  }

  ros::AsyncSpinner spinner(2);
  spinner.start();

  sim::SimROSRate rate(sim::SimLoopHz(), 1.f);

  ROS_INFO("Sleep time: %ld ns (busy wait: %ld ns)", rate.nsec.toNSec(), rate.nsec_busy_wait.toNSec());

  std::chrono::high_resolution_clock::time_point start;

  start = std::chrono::high_resolution_clock::now();
  
  rate.start();

  while (ros::ok())
  {
    
    sim::SimStepTimed();

    rate.sleep();

    ROS_DEBUG_STREAM("Loop time: " << std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start).count()/1000.f << " ms");

    start = std::chrono::high_resolution_clock::now();
  
  }

  spinner.stop();
  sim::SimCleanupPhysics();

  return 0;

}

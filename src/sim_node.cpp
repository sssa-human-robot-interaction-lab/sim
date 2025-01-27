#include <sim/sim_api.h>
#include <sim/sim_ros_rate.hpp>

using namespace sim;

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "sim");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");

  if(!SimROSInit(nh,nh_private))
  {
    ROS_ERROR_STREAM("Failed to initialize simulation");
    return -1;
  }
  SimROSInitStack(nh);

  if(nh.hasParam("home/name") && nh.hasParam("home/position"))
  {
    std::vector<std::string> name;
    std::vector<double> position;
    nh.getParam("home/name", name);
    nh.getParam("home/position", position);
    ROS_INFO_STREAM("Found home position.");
    if(!SimSetHomeNamed(name, position))
    {
      ROS_ERROR_STREAM("Failed to set home position.");
      return -1;
    }
  }

  ros::AsyncSpinner spinner(2);
  spinner.start();

  SimROSRate rate(SimLoopHz(), 1.f);

  ROS_INFO("Sleep time: %ld ns (busy wait: %ld ns)", rate.nsec.toNSec(), rate.nsec_busy_wait.toNSec());

  std::chrono::high_resolution_clock::time_point start;
  std::chrono::high_resolution_clock::time_point end;

  start = std::chrono::high_resolution_clock::now();
  
  rate.start();

#define SIM_STEPS 100
#if SIM_STEPS > 0
  float duration = 0;
  for (unsigned int i = 0; i < SIM_STEPS; i++)
#else
  while (ros::ok())
#endif
  {
    
    if(!SimAdvanceTimed())
    {
      ROS_ERROR_STREAM_THROTTLE(1, "Failed to advance simulation");
      std::cout << "Press any key to reset simulation >";
      std::cin.get();
      SimReset();
      std::cout << "Done!" << std::endl;
    }
#if SIM_STEPS > 0
    duration += std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start).count()/1000.f;
#endif
    rate.sleep();

    end = std::chrono::high_resolution_clock::now();
  
    ROS_DEBUG_STREAM_THROTTLE(1, "Loop time: " << std::chrono::duration_cast<std::chrono::microseconds>(end - start).count()/1000.f << " ms");

    start = std::chrono::high_resolution_clock::now();
  }
#if SIM_STEPS > 0
  ROS_INFO_STREAM("Simulation step time: " << duration/float(SIM_STEPS) << " ms");
  ROS_WARN_STREAM("Simulation steps completed");
#endif
  spinner.stop();
  SimCleanupPhysics();

  return 0;

}

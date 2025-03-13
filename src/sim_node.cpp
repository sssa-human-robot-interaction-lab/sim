#include <rclcpp/rclcpp.hpp>
#include <sim/sim_api.h>

using namespace sim;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("sim");

  if(!SimROSInit(node))
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to initialize simulation");
    return -1;
  }
  SimROSInitStack(node);

  // Check for home parameters
  std::vector<std::string> name;
  std::vector<double> position;
  if(node->has_parameter("home.name") && node->has_parameter("home.position"))
  {
    node->get_parameter("home.name", name);
    node->get_parameter("home.position", position);
    RCLCPP_INFO(node->get_logger(), "Found home position.");
    if(!SimSetHomeNamed(name, position))
    {
      RCLCPP_ERROR(node->get_logger(), "Failed to set home position.");
      return -1;
    }
  }

  auto executor = rclcpp::executors::MultiThreadedExecutor();
  executor.add_node(node);

  rclcpp::Rate rate(SimLoopHz());

  std::chrono::high_resolution_clock::time_point start;
  std::chrono::high_resolution_clock::time_point end;

  start = std::chrono::high_resolution_clock::now();
  
#define SIM_STEPS 0
#if SIM_STEPS > 0
  float duration = 0;
  for (unsigned int i = 0; i < SIM_STEPS; i++)
#else
  while (rclcpp::ok())
#endif
  {
    if(!SimAdvanceTimed())
    {
      RCLCPP_ERROR_THROTTLE(node->get_logger(), 
                           *node->get_clock(), 1000, 
                           "Failed to advance simulation");
      std::cout << "Press any key to reset simulation >";
      std::cin.get();
      SimReset();
      std::cout << "Done!" << std::endl;
    }
#if SIM_STEPS > 0
    duration += std::chrono::duration_cast<std::chrono::microseconds>(
                 std::chrono::high_resolution_clock::now() - start).count()/1000.f;
#endif
    rate.sleep();

    end = std::chrono::high_resolution_clock::now();
  
    RCLCPP_DEBUG_THROTTLE(node->get_logger(), 
                         *node->get_clock(), 1000,
                         "Loop time: %.2f ms", 
                         std::chrono::duration_cast<std::chrono::microseconds>(
                           end - start).count()/1000.f);

    start = std::chrono::high_resolution_clock::now();
    executor.spin_some();
  }

#if SIM_STEPS > 0
  RCLCPP_INFO(node->get_logger(), "Simulation step time: %.2f ms", duration/float(SIM_STEPS));
  RCLCPP_INFO(node->get_logger(), "Simulation steps completed");
#endif

  SimCleanupPhysics();
  rclcpp::shutdown();
  return 0;
}

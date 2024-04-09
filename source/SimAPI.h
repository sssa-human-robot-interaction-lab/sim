#ifndef SIM_API_H
#define SIM_API_H

#include <sched.h>

#include "SimInit.hpp"

namespace sim
{

  bool SimScheduleCPUs(std::vector<int> cpus)
  {
    cpu_set_t cpu_set;
    CPU_ZERO(&cpu_set);
    for (auto it : cpus)
    {
      CPU_SET(it, &cpu_set);
    }

    if (sched_setaffinity(getpid(), sizeof(cpu_set_t), &cpu_set) == -1)
    {
      return false;
    }
    return true;
  }
  
  template <typename T>
  T SimParseArg(const std::string& input) 
  {
    return NULL;
  }

  template <>
  std::string SimParseArg<std::string>(const std::string& input) 
  {
    return std::string(input);
  }

  template <>
  int SimParseArg<int>(const std::string& input) 
  {
    return std::stoi(input);
  }

  template <typename T>
  std::vector<T> SimParseArgList(const std::string& input, char delimiter = ',') 
  {
    std::vector<T> result;
    std::istringstream stream(input);
    std::string token;

    while (std::getline(stream, token, delimiter)) {
        result.push_back(SimParseArg<T>(token));
    }

    return result;
  }

  bool SimROSInit(ros::NodeHandle nh, int* loop_hz, ros::NodeHandle nh_private)
  {
      if(nh_private.hasParam("loop_hz"))
      {
        nh_private.getParam("loop_hz", *loop_hz);
      }

      float horizon = 0.2f;
      if(nh_private.hasParam("horizon"))
      {
        nh_private.getParam("horizon", horizon);
      }

      std::vector<int> cpus;
      if(nh_private.hasParam("affinity_mask"))
      {
        ROS_INFO_STREAM("Found CPU affinity mask");

        std::string cpus_string;
        nh_private.getParam("affinity_mask", cpus_string);

        if (cpus_string.empty())
        {
          nh_private.getParam("affinity_mask", cpus);
        }
        else
        {
          cpus = SimParseArgList<int>(cpus_string);
        }

        if(!SimScheduleCPUs(cpus))
        {
          ROS_ERROR_STREAM("Failed to set CPU affinity");
          return false;
        }
      }

      return SimInit(nh, *loop_hz, horizon, cpus);
  }

} // namespace sim

#endif // SIM_API_H
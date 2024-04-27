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

      return SimInit(nh, *loop_hz, horizon);
  }

} // namespace sim

#endif // SIM_API_H
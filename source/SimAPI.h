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

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private)
  {
    	gParams = new SimInitParams();
      
      if(nh_private.hasParam("loop_hz"))
      {
        nh_private.getParam("loop_hz", gParams->loop_hz);
      }

      if(nh_private.hasParam("horizon"))
      {
        nh_private.getParam("horizon", gParams->horizon);
      }

      if(nh_private.hasParam("substeps"))
      {
        nh_private.getParam("substeps", gParams->substeps);
      }

      if(nh_private.hasParam("contact_rest_offset"))
      {
        nh_private.getParam("contact_rest_offset", gParams->contact_rest_offset);
      }
      
      return SimInit(nh);
  }

} // namespace sim

#endif // SIM_API_H
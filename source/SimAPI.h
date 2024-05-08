#ifndef SIM_API_H
#define SIM_API_H

#include "SimInit.hpp"
#include "SimROSRate.hpp"

namespace sim
{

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

      if(nh_private.hasParam("contact_threshold"))
      {
        float contact_threshold;
        nh_private.getParam("contact_threshold", contact_threshold);
        gParams->contact_rest_offset = contact_threshold/2.f;
      }
      
      return SimInit(nh);
  }

} // namespace sim

#endif // SIM_API_H
#include "sim/SimAPI.h"

#include "SimInit.hpp"

namespace sim
{

  void SimCleanupPhysics()
  {
    cleanupPhysics();
  }

  float SimLoopHz()
  {
    return gParams->loop_hz;
  }

  void SimStepTimed()
  {
    if(!gTimes->time<bool>(stepPhysics, &gTimes->total))
    {
      ROS_ERROR_STREAM("Failed to solve OCP!");
    }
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

  void SimROSInitParams(ros::NodeHandle nh)
  {
    rSim = new SimROS(nh, gParams->loop_hz);
    rSim->pub->publish_params();
  }

  bool SimSetHome(std::vector<std::string> name, std::vector<double> position)
  {
    for (auto name_ : name)
    {
      if (gJointsData->find(name_) == gJointsData->end())
      {
        ROS_ERROR_STREAM("Joint '" << name_ << "' not found in home position.");
        return false;
      }
    }
    if (name.size() != position.size())
    {
      ROS_ERROR_STREAM("Number of joint names and home positions do not match.");
      return false;
    }
    for (int i = 0; i < name.size(); i++)
    {
      gJointsData->at(name[i]).position_ptr = new PxReal(position[i]);
    }
    sim::SimStepFk();
    return true;
  }

} // namespace sim

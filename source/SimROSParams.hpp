#ifndef SIM_ROS_PARAMS_HPP
#define SIM_ROS_PARAMS_HPP

#include <map>
#include <string>

#include <ros/ros.h>

namespace sim
{

  std::vector<std::pair<std::string, std::string>> SimROSGetUserDisabledPairs(const ros::NodeHandle* nh, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::pair<std::string, std::string>> disabled_pairs;
    if(nh->hasParam("user_disabled_pairs"))
    {
      XmlRpc::XmlRpcValue user_disabled_pairs;
      nh->getParam("user_disabled_pairs", user_disabled_pairs);
      if(user_disabled_pairs.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        for(int i = 0; i < user_disabled_pairs.size(); i++)
        {
          if(user_disabled_pairs[i].getType() == XmlRpc::XmlRpcValue::TypeArray)
          {
            if(user_disabled_pairs[i].size() == 2)
            {
              if(user_disabled_pairs[i][0].getType() == XmlRpc::XmlRpcValue::TypeString && user_disabled_pairs[i][1].getType() == XmlRpc::XmlRpcValue::TypeString)
              {
                std::string link1 = static_cast<std::string>(user_disabled_pairs[i][0]);
                std::string link2 = static_cast<std::string>(user_disabled_pairs[i][1]);
                if (urdf_model.getLink(link1) == nullptr)
                {
                  ROS_ERROR_STREAM("Link " << link1 << " not found in URDF, nothing to disable for pair " << link1 << " - " << link2);
                  continue;
                }
                else if (urdf_model.getLink(link2) == nullptr)
                {
                  ROS_ERROR_STREAM("Link " << link2 << " not found in URDF, nothing to disable for pair " << link1 << " - " << link2);
                  continue;
                } 
                disabled_pairs.emplace_back(link1, link2);
              }
            }
          }
        }
      }
    }
    return disabled_pairs;
  }

  std::vector<std::string> SimROSGetUserForcedLinkChecks(const ros::NodeHandle* nh, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::string> user_forced_link_checks;
    if(nh->hasParam("user_forced_link_checks"))
    {
      nh->getParam("user_forced_link_checks", user_forced_link_checks);
    }
    for (auto link : user_forced_link_checks)
    {
      if (urdf_model.getLink(link) == nullptr)
      {
        ROS_ERROR_STREAM("Link " << link << " not found in URDF, nothing to force for collision checks");
        user_forced_link_checks.erase(std::remove(user_forced_link_checks.begin(), user_forced_link_checks.end(), link), user_forced_link_checks.end());
      }
    }
    return user_forced_link_checks;
  }

  std::map<std::string, double> SimROSGetUserDisabledJoints(const ros::NodeHandle* nh, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, double> disabled_joints;
    if(nh->hasParam("user_disabled_joints"))
    {
      XmlRpc::XmlRpcValue user_disabled_joints;
      nh->getParam("user_disabled_joints", user_disabled_joints);
      if(user_disabled_joints.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        for(int i = 0; i < user_disabled_joints.size(); i++)
        {
          if(user_disabled_joints[i].getType() == XmlRpc::XmlRpcValue::TypeStruct)
          {
            if(user_disabled_joints[i].hasMember("name") && user_disabled_joints[i].hasMember("angle"))
            {
              if(user_disabled_joints[i]["name"].getType() == XmlRpc::XmlRpcValue::TypeString && user_disabled_joints[i]["angle"].getType() == XmlRpc::XmlRpcValue::TypeDouble)
              {
                std::string joint_name = static_cast<std::string>(user_disabled_joints[i]["name"]);
                if (urdf_model.getJoint(joint_name) == nullptr)
                {
                  ROS_ERROR_STREAM("Joint " << joint_name << " not found in URDF, nothing to disable");
                  continue;
                }
                double angle = static_cast<double>(user_disabled_joints[i]["angle"]);
                disabled_joints[joint_name] = angle;
                ROS_WARN_STREAM("Disabling joint " << joint_name << " at " << angle << " rad");
              }
            }
          }
        }
      }
    }
    return disabled_joints;
  }

  std::map<std::string, SimUserJointLimits*> SimROSGetUserLimitedJoints(const ros::NodeHandle* nh, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, SimUserJointLimits*> limited_joints;
    if(nh->hasParam("user_limited_joints"))
    {
      XmlRpc::XmlRpcValue user_limited_joints;
      nh->getParam("user_limited_joints", user_limited_joints);
      if(user_limited_joints.getType() == XmlRpc::XmlRpcValue::TypeArray)
      {
        for(int i = 0; i < user_limited_joints.size(); i++)
        {
          if(user_limited_joints[i].getType() == XmlRpc::XmlRpcValue::TypeStruct)
          {
            if(user_limited_joints[i].hasMember("name"))
            {
              std::string joint_name = static_cast<std::string>(user_limited_joints[i]["name"]);
              if (urdf_model.getJoint(joint_name) == nullptr)
              {
                ROS_ERROR_STREAM("Joint " << joint_name << " not found in URDF, no limits to set");
                continue;
              }
              if(!user_limited_joints[i].hasMember("lower") && !user_limited_joints[i].hasMember("upper"))
              {
                ROS_ERROR_STREAM("No limits defined for joint " << joint_name);
                continue;
              }
              limited_joints[joint_name] = new SimUserJointLimits(joint_name);
              if(user_limited_joints[i].hasMember("lower"))
              {
                limited_joints[joint_name]->lower = true;
                limited_joints[joint_name]->lower_limit = static_cast<double>(user_limited_joints[i]["lower"]);
              }
              if(user_limited_joints[i].hasMember("upper"))
              {
                limited_joints[joint_name]->upper = true;
                limited_joints[joint_name]->upper_limit = static_cast<double>(user_limited_joints[i]["upper"]);
              }
              ROS_WARN_STREAM(limited_joints[joint_name]->info());
            }
          }
        }
      }
    }
    return limited_joints;
  }

} 

#endif
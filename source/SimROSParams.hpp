#ifndef SIM_ROS_PARAMS_HPP
#define SIM_ROS_PARAMS_HPP

#include <map>
#include <string>
#include <rclcpp/rclcpp.hpp>

namespace sim
{

  std::vector<std::pair<std::string, std::string>> SimROSGetUserDisabledPairs(rclcpp::Node::SharedPtr node, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::pair<std::string, std::string>> disabled_pairs;
    
    if(node->has_parameter("user_disabled_pairs"))
    {
      // Convert to ROS2 parameter handling
      std::vector<std::vector<std::string>> user_disabled_pairs;
      node->get_parameter("user_disabled_pairs", user_disabled_pairs);
      
      for(const auto& pair : user_disabled_pairs) {
        if(pair.size() == 2) {
          std::string link1 = pair[0];
          std::string link2 = pair[1];
          if (urdf_model.getLink(link1) == nullptr)
          {
            RCLCPP_ERROR(node->get_logger(), "Link %s not found in URDF, nothing to disable for pair %s - %s", link1.c_str(), link1.c_str(), link2.c_str());
            continue;
          }
          else if (urdf_model.getLink(link2) == nullptr)
          {
            RCLCPP_ERROR(node->get_logger(), "Link %s not found in URDF, nothing to disable for pair %s - %s", link2.c_str(), link1.c_str(), link2.c_str());
            continue;
          } 
          disabled_pairs.emplace_back(link1, link2);
        }
      }
    }
    return disabled_pairs;
  }

  std::vector<std::string> SimROSGetUserForcedLinkChecks(rclcpp::Node::SharedPtr node, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::string> user_forced_link_checks;
    if(node->has_parameter("user_forced_link_checks"))
    {
      node->get_parameter("user_forced_link_checks", user_forced_link_checks);
    }
    for (auto link : user_forced_link_checks)
    {
      if (urdf_model.getLink(link) == nullptr)
      {
        RCLCPP_ERROR(node->get_logger(), "Link %s not found in URDF, nothing to force for collision checks", link.c_str());
        user_forced_link_checks.erase(std::remove(user_forced_link_checks.begin(), user_forced_link_checks.end(), link), user_forced_link_checks.end());
      }
    }
    return user_forced_link_checks;
  }

  std::map<std::string, double> SimROSGetUserDisabledJoints(rclcpp::Node::SharedPtr node, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, double> disabled_joints;
    if(node->has_parameter("user_disabled_joints"))
    {
      // Convert to ROS2 parameter handling
      std::vector<rclcpp::Parameter> user_disabled_joints;
      node->get_parameters("user_disabled_joints", user_disabled_joints);
      
      for(const auto& joint : user_disabled_joints) {
        if(joint.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
          std::vector<std::string> joint_info = joint.as_string_array();
          if(joint_info.size() == 2) {
            std::string joint_name = joint_info[0];
            double angle = std::stod(joint_info[1]);
            if (urdf_model.getJoint(joint_name) == nullptr)
            {
              RCLCPP_ERROR(node->get_logger(), "Joint %s not found in URDF, nothing to disable", joint_name.c_str());
              continue;
            }
            disabled_joints[joint_name] = angle;
            RCLCPP_WARN(node->get_logger(), "Disabling joint %s at %f rad", joint_name.c_str(), angle);
          }
        }
      }
    }
    return disabled_joints;
  }

  std::map<std::string, SimUserJointLimits*> SimROSGetUserLimitedJoints(rclcpp::Node::SharedPtr node, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, SimUserJointLimits*> limited_joints;
    if(node->has_parameter("user_limited_joints"))
    {
      // Convert to ROS2 parameter handling
      std::vector<rclcpp::Parameter> user_limited_joints;
      node->get_parameters("user_limited_joints", user_limited_joints);
      
      for(const auto& joint : user_limited_joints) {
        if(joint.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
          std::vector<std::string> joint_info = joint.as_string_array();
          if(joint_info.size() >= 1) {
            std::string joint_name = joint_info[0];
            if (urdf_model.getJoint(joint_name) == nullptr)
            {
              RCLCPP_ERROR(node->get_logger(), "Joint %s not found in URDF, no limits to set", joint_name.c_str());
              continue;
            }
            limited_joints[joint_name] = new SimUserJointLimits(joint_name);
            if(joint_info.size() > 1) {
              limited_joints[joint_name]->lower = true;
              limited_joints[joint_name]->lower_limit = std::stod(joint_info[1]);
            }
            if(joint_info.size() > 2) {
              limited_joints[joint_name]->upper = true;
              limited_joints[joint_name]->upper_limit = std::stod(joint_info[2]);
            }
            RCLCPP_WARN(node->get_logger(), "%s", limited_joints[joint_name]->info().c_str());
          }
        }
      }
    }
    return limited_joints;
  }

} 

#endif
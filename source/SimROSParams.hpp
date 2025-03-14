#ifndef SIM_ROS_PARAMS_HPP
#define SIM_ROS_PARAMS_HPP

#include <map>
#include <string>
#include <rclcpp/rclcpp.hpp>

namespace sim
{
  
  template <class T>
  std::vector<std::pair<std::string, std::string>> SimROSGetUserDisabledPairs(std::shared_ptr<T> node, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::pair<std::string, std::string>> disabled_pairs;
    
    node->declare_parameter("user_disabled_pairs", rclcpp::ParameterValue());
    std::vector<std::vector<std::string>> user_disabled_pairs;
    
    if (node->get_parameter("user_disabled_pairs").get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
        RCLCPP_WARN(node->get_logger(), "Parameter user_disabled_pairs not set.");
    } else {
        auto yaml_data = node->get_parameter("user_disabled_pairs").as_string_array();
        for (const auto &entry : yaml_data) {
            std::vector<std::string> pair;
            std::stringstream ss(entry);
            std::string item;
            while (std::getline(ss, item, ',')) {
                pair.push_back(item);
            }
            user_disabled_pairs.push_back(pair);
        }
    }
    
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
    
    return disabled_pairs;
  }
  
  template <class T>
  std::vector<std::string> SimROSGetUserForcedLinkChecks(std::shared_ptr<T> node, const urdf::ModelInterface& urdf_model)
  {
    std::vector<std::string> user_forced_link_checks;
    node->declare_parameter("user_forced_link_checks", user_forced_link_checks);
    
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
  
  template <class T>
  std::map<std::string, double> SimROSGetUserDisabledJoints(std::shared_ptr<T> node, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, double> disabled_joints;

    std::vector<std::string> user_disabled_joints_flat;
    node->get_parameter("user_disabled_joints", user_disabled_joints_flat);

    for (const auto &entry : user_disabled_joints_flat) {
        std::stringstream ss(entry);
        std::vector<std::string> joint_info;
        std::string item;

        while (std::getline(ss, item, ',')) {
            joint_info.push_back(item);
        }

        if (joint_info.size() == 2) {
            std::string joint_name = joint_info[0];
            double angle = std::stod(joint_info[1]);

            if (urdf_model.getJoint(joint_name) == nullptr) {
                RCLCPP_ERROR(node->get_logger(), "Joint %s not found in URDF, nothing to disable", joint_name.c_str());
                continue;
            }

            disabled_joints[joint_name] = angle;
            RCLCPP_WARN(node->get_logger(), "Disabling joint %s at %f rad", joint_name.c_str(), angle);
        }
    }

    return disabled_joints;
  }
  
  template <class T>
  std::map<std::string, SimUserJointLimits*> SimROSGetUserLimitedJoints(std::shared_ptr<T> node, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, SimUserJointLimits*> limited_joints;

    node->declare_parameter("user_limited_joints", std::vector<std::string>{});

    std::vector<std::string> user_limited_joints_flat;
    node->get_parameter("user_limited_joints", user_limited_joints_flat);

    for (const auto &entry : user_limited_joints_flat) {
        std::stringstream ss(entry);
        std::vector<std::string> joint_info;
        std::string item;

        while (std::getline(ss, item, ',')) {
            joint_info.push_back(item);
        }

        if (joint_info.empty()) continue;

        std::string joint_name = joint_info[0];

        if (urdf_model.getJoint(joint_name) == nullptr) {
            RCLCPP_ERROR(node->get_logger(), "Joint %s not found in URDF, no limits to set", joint_name.c_str());
            continue;
        }

        limited_joints[joint_name] = new SimUserJointLimits(joint_name);

        try {
            if (joint_info.size() > 1) {
                limited_joints[joint_name]->lower = true;
                limited_joints[joint_name]->lower_limit = std::stod(joint_info[1]);
            }
            if (joint_info.size() > 2) {
                limited_joints[joint_name]->upper = true;
                limited_joints[joint_name]->upper_limit = std::stod(joint_info[2]);
            }
        } catch (const std::exception &e) {
            RCLCPP_ERROR(node->get_logger(), "Invalid limit value for joint %s: %s", joint_name.c_str(), e.what());
            continue;
        }

        RCLCPP_WARN(node->get_logger(), "%s", limited_joints[joint_name]->info().c_str());
    }
    
    return limited_joints;
  }
  
  template <class T>
  std::map<std::string, std::pair<PxReal, PxReal>> SimROSGetJointStateLimits(std::shared_ptr<T> node, const urdf::ModelInterface& urdf_model)
  {
    std::map<std::string, std::pair<PxReal, PxReal>> joint_limits;

    node->declare_parameter("joint_limits.name", std::vector<std::string>{});
    node->declare_parameter("joint_limits.min_position", std::vector<double>{});
    node->declare_parameter("joint_limits.max_position", std::vector<double>{});

    std::vector<std::string> names;
    std::vector<double> min_positions;
    std::vector<double> max_positions;

    if (node->get_parameter("joint_limits.name").get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      names = node->get_parameter("joint_limits.name").as_string_array();
      min_positions = node->get_parameter("joint_limits.min_position").as_double_array();
      max_positions = node->get_parameter("joint_limits.max_position").as_double_array();

      for (const auto& name : names) {
        if (urdf_model.getJoint(name) == nullptr) {
          RCLCPP_ERROR(node->get_logger(), 
            "Joint '%s' not found in joint limits, cannot proceed with batch setting (joint state like)", 
            name.c_str());
          return joint_limits;
        }
      }

      if (names.size() != min_positions.size() || names.size() != max_positions.size()) {
        RCLCPP_ERROR(node->get_logger(), 
          "Number of joint names and joint limits do not match, which is mandatory for batch setting (joint state like)");
        return joint_limits;
      }

      RCLCPP_INFO(node->get_logger(), "Found joint limits.");
      for (size_t i = 0; i < names.size(); i++) {
        joint_limits[names[i]] = std::make_pair((PxReal)min_positions[i], (PxReal)max_positions[i]);
      }
    }

    return joint_limits;
  }

} // namespace sim 

#endif
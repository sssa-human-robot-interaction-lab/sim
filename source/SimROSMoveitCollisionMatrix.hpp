#ifndef SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP
#define SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit_setup_srdf_plugins/compute_default_collisions.h>
#include <rclcpp/rclcpp.hpp>

#include "SimData.hpp"
#include "SimROSParams.hpp"

namespace sim
{
  
  SimCollisionMatrix SimROSMoveitGenerateCollisionMasks(const rclcpp::Node::SharedPtr node, const urdf::ModelInterface& urdf_model, bool verbose = false)
  {
    SimCollisionMatrix cm;

    robot_model_loader::RobotModelLoaderPtr robot_model_loader = std::make_shared<robot_model_loader::RobotModelLoader>(node, "robot_description");
    const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader->getModel();
  
    planning_scene::PlanningSceneConstPtr planning_scene(new planning_scene::PlanningScene(kinematic_model));

    unsigned int progress = 0;
    moveit_setup::srdf_setup::LinkPairMap pairs = moveit_setup::srdf_setup::computeDefaultCollisions(planning_scene, &progress, true, 100000, 0.95, verbose);      

    unsigned int c = 0;
    for (auto link : urdf_model.links_)
    {
      cm.id[link.first] = c;
      cm.name[c] = link.first;
      cm.matrix[cm.id[link.first]] = std::vector<unsigned int>(0);
      c++;
    }

    for (auto pair : pairs)
    {
      if(pair.second.disable_check)
      {
        cm.matrix[cm.id[pair.first.first]].push_back(cm.id[pair.first.second]);
      }
    }

    std::vector<std::pair<std::string, std::string>> disabled_pairs = SimROSGetUserDisabledPairs(node, urdf_model);
    for (const auto& pair : disabled_pairs)
    {
      const std::string& link1 = pair.first;
      const std::string& link2 = pair.second;
      if(cm.id.find(link1) != cm.id.end() && cm.id.find(link2) != cm.id.end())
      {
        if (std::find(cm.matrix[cm.id[link1]].begin(), cm.matrix[cm.id[link1]].end(), cm.id[link2]) == cm.matrix[cm.id[link1]].end())
        {
          cm.matrix[cm.id[link1]].push_back(cm.id[link2]);
          RCLCPP_WARN_STREAM(node->get_logger(), "User disabled collision between " << link1 << " and " << link2);
        }
      }
    }

    std::vector<std::string> user_forced_link_checks = SimROSGetUserForcedLinkChecks(node, urdf_model);
    for (auto link : user_forced_link_checks)
    {
      if(cm.id.find(link) != cm.id.end())
      {
        cm.matrix[cm.id[link]].clear();
        RCLCPP_WARN_STREAM(node->get_logger(), "User forced link checks for " << link);
      }
    }

    for (auto it : cm.matrix)
    {
      it.second.shrink_to_fit();
    }

    return cm; 
  }

} // namespace sim

#endif // SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP
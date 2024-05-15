#ifndef SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP
#define SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/setup_assistant/tools/compute_default_collisions.h>

#include "SimData.hpp"

namespace sim
{
  
  SimCollisionMatrix SimROSMoveitGenerateCollisionMasks(const ros::NodeHandle* nh, const urdf::ModelInterface& urdf_model, bool verbose = false)
  {
    SimCollisionMatrix cm;

    robot_model_loader::RobotModelLoader robot_model_loader("robot_description");
    const moveit::core::RobotModelPtr& kinematic_model = robot_model_loader.getModel();
  
    planning_scene::PlanningSceneConstPtr planning_scene(new planning_scene::PlanningScene(kinematic_model));

    unsigned int progress = 0;
    moveit_setup_assistant::LinkPairMap pairs = moveit_setup_assistant::computeDefaultCollisions(planning_scene, &progress, true, 100000, 0.95, verbose);      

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
                if(cm.id.find(link1) != cm.id.end() && cm.id.find(link2) != cm.id.end())
                {
                  if (std::find(cm.matrix[cm.id[link1]].begin(), cm.matrix[cm.id[link1]].end(), cm.id[link2]) == cm.matrix[cm.id[link1]].end())
                  {
                    cm.matrix[cm.id[link1]].push_back(cm.id[link2]);
                    ROS_WARN_STREAM("User disabled collision between " << link1 << " and " << link2);
                  }
                }
              }
            }
          }
        }
      }
    }

    if(nh->hasParam("user_forced_link_checks"))
    {
      std::vector<std::string> user_forced_link_checks;
      nh->getParam("user_forced_link_checks", user_forced_link_checks);
      for (auto link : user_forced_link_checks)
      {
        if(cm.id.find(link) != cm.id.end())
        {
          cm.matrix[cm.id[link]].clear();
          ROS_WARN_STREAM_ONCE("User forced link checks for " << link);
        }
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
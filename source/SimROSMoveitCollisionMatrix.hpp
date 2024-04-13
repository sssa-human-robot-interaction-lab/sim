#ifndef SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP
#define SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/setup_assistant/tools/compute_default_collisions.h>

#include "SimData.hpp"

namespace sim
{
  
  SimCollisionMatrix SimROSMoveitGenerateCollisionMasks(const urdf::ModelInterface& urdf_model, bool verbose = false)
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

    for (auto it : cm.matrix)
    {
      it.second.shrink_to_fit();
    }

    return cm; 
  }

} // namespace sim

#endif // SIM_ROS_MOVEIT_COLLISION_MATRIX_HPP
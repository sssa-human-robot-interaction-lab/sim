// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_INIT_H
#define SIM_INIT_H

#include "SimInitPhysics.hpp"
#include "SimGripperURDF.hpp"
#include "SimROS.hpp"
#include "SimROSParams.hpp"
#include "rclcpp/rclcpp.hpp"
#include <urdf/model.h>

template<class T>
bool SimInit(std::shared_ptr<T> node, const std::string& urdf_string)
{

  gDt = 1.f/gParams->loop_hz;

  if(!initPhysics())
  {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Failed to initialize physics: " << gInitStream);
    return false;
  }

  urdf::Model urdf_model;
  if(!urdf_model.initString(urdf_string))
  {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Failed to parse URDF");
    return false;
  }

  RCLCPP_INFO_STREAM(node->get_logger(), "Found robot description: " << urdf_model.getName());
  
  std::string fixed_frame;
  if(!node->get_parameter("fixed_frame", fixed_frame))
  {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Failed to retrieve fixed_frame");
    return false;
  }

  std::vector<std::string> fixed_frames = SimGetEndEffectors(fixed_frame);

  std::string end_effector;
  if(!node->get_parameter("end_effector", end_effector))
  {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Failed to retrieve end_effector");
    return false;
  }

  std::vector<std::string> end_effectors = SimGetEndEffectors(end_effector);

  std::string root_frame;
  if(fixed_frames.size() != 1)
  {
    if(!node->get_parameter("root_frame", root_frame))
    {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Failed to retrieve root_frame");
      return false;
    }
  }
  else
  {
    root_frame = fixed_frame;
  }

  if(urdf_model.getLink(root_frame) == nullptr)
  {
    RCLCPP_ERROR_STREAM(node->get_logger(), "Root frame link '" << root_frame << "' not found in URDF");
    return false;
  }
  RCLCPP_INFO_STREAM(node->get_logger(), "Using root frame: " << root_frame);

  if(fixed_frames.size() != end_effectors.size())
  {
    if(fixed_frames.size() == 1)
    {
      fixed_frames.resize(end_effectors.size(), fixed_frames[0]);
    }
    else
    {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Number of fixed frames and end effectors must be equal or fixed frames must be 1");
      return false;
    }
  }

  for (auto it = fixed_frames.begin(); it != fixed_frames.end(); ++it)
  {
    if(urdf_model.getLink(*it) == nullptr)
    {
      RCLCPP_ERROR_STREAM(node->get_logger(), "Fixed frame link '" << fixed_frame << "' not found in URDF");
      return false;
    }
    RCLCPP_INFO_STREAM(node->get_logger(), "Found fixed frame: " << *it);
  }

  for( auto it = end_effectors.begin(); it != end_effectors.end(); ++it)
  {
    if(urdf_model.getLink(*it) == nullptr)
    {
      RCLCPP_ERROR_STREAM(node->get_logger(), "End effector link '" << *it << "' not found in URDF");
      return false;
    }
    RCLCPP_INFO_STREAM(node->get_logger(), "Found end effector: " << *it);
  }

  gJointLimits = new std::map<std::string, std::pair<PxReal, PxReal>>(SimROSGetJointStateLimits(node, urdf_model));
  
  KDL::Tree kdl_tree;
  kdl_parser::treeFromUrdfModel(urdf_model, kdl_tree);

  std::vector<std::vector<urdf::LinkConstSharedPtr>> chain_links(end_effectors.size());
  std::vector<std::vector<urdf::LinkConstSharedPtr>> subgroup_links(end_effectors.size());
  std::vector<urdf::LinkConstSharedPtr> all_chain_links;

  for( unsigned int i = 0; i < end_effectors.size(); i++ )
  {
    SimGetChainLinks(&chain_links[i], urdf_model, fixed_frames[i], end_effectors[i].c_str());
    SimGetSubGroupLinks(chain_links[i].back(), &subgroup_links[i]);
    all_chain_links.insert(all_chain_links.end(), chain_links[i].begin(), chain_links[i].end());
    all_chain_links.insert(all_chain_links.end(), subgroup_links[i].begin(), subgroup_links[i].end());
  }

  std::vector<urdf::LinkConstSharedPtr> other_links = SimGetOtherLinks(urdf_model, all_chain_links);

  RCLCPP_INFO_STREAM(node->get_logger(), "\033[1;36mBuilding simulation scene, this may take a while...\033[0m");

  gTimes->tic();

  gCollisionMatrix = new SimCollisionMatrix(SimROSMoveitGenerateCollisionMasks(node, urdf_model));

  gTimes->toc();

  RCLCPP_INFO(node->get_logger(), "Collision matrix generated in %.1f s", gTimes->total/1000.f);

  gTimes->total = 0.f;

#if !TF_SUBGROUPS
  std::map<std::string, double> disabled_joints = SimROSGetUserDisabledJoints(node, urdf_model);
  std::map<std::string, SimUserJointLimits*> limited_joints = SimROSGetUserLimitedJoints(node, urdf_model);
#else
  RCLCPP_INFO_STREAM(node->get_logger(), "TF_SUBGROUPS enabled, skipping disabled and limited joints processing");
#endif

  std::map<std::string, PxRigidActor*> rigid_actors_map;
  rigid_actors_map[urdf_model.getRoot()->name] = gPhysics->createRigidStatic(PxTransform(PxIdentity));
  for (unsigned int i = 0; i < other_links.size(); i++)
  {
    SimInsertOtherLink(other_links[i], rigid_actors_map);  
  }

  gScene->addAggregate(*gStaticAggregate);

  gArticulationPtrBuffer.resize(end_effectors.size());

  gArticulationAggregates = new PxAggregate*[end_effectors.size()];

  for (unsigned int i = 0; i < chain_links.size(); ++i)
  {
    
    PxArticulationReducedCoordinate* new_articulation_ptr = gPhysics->createArticulationReducedCoordinate();
    new_articulation_ptr->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    new_articulation_ptr->setSolverIterationCounts(1U,1U);
  
    std::vector<urdf::LinkConstSharedPtr> chain = chain_links[i];
    fixed_frame = fixed_frames[i];
    end_effector = end_effectors[i];
    
    std::map<std::string, PxArticulationLink*> link_map;
    if(chain.front()->getParent() != nullptr)
    {
      link_map[chain.front()->name] = new_articulation_ptr->createLink(NULL, rigid_actors_map[chain.front()->getParent()->name]->getGlobalPose()*SimROSMsgToPx(chain.front()->parent_joint->parent_to_joint_origin_transform));
    }
    else
    {
      link_map[chain.front()->name] = new_articulation_ptr->createLink(NULL, PxTransform(PxIdentity));
    }
    SimInsertChainLinkShape(chain.front(), link_map);
    for (unsigned int i = 0; i < chain.size(); i++)
    {
      SimInsertChainLink(new_articulation_ptr, chain[i], link_map);  
    }

    gArticulationAggregates[i] = gPhysics->createAggregate(32, 32, PxGetAggregateFilterHint(PxAggregateType::eGENERIC, true));

#if TF_SUBGROUPS
    for (unsigned int j = 0; j < subgroup_links[i].size(); j++)
    {
      SimInsertSubgroupLink(subgroup_links[i][j], link_map, chain_links[i]);
    }
#else
    SimGripperData* gripper = SimInitGripperAggregate(urdf_model, end_effector, link_map, chain_links[i], disabled_joints, limited_joints);
#endif

    gArticulationAggregates[i]->addArticulation(*new_articulation_ptr);
    
    gScene->addAggregate(*gArticulationAggregates[i]);

#if TF_SUBGROUPS
    gArticulationPtrBuffer[i] = new SimArticulationData(i, new_articulation_ptr, link_map[end_effector], fixed_frame, gJointsData->size());
#else
    gArticulationPtrBuffer[i] = new SimArticulationData(i, new_articulation_ptr, link_map[end_effector], fixed_frame, gJointsData->size(), gripper);
#endif
#if !USE_GSL
    gArticulationPtrBuffer[i]->init_dot_solver(kdl_tree);
#endif
  }   

#if !TF_SUBGROUPS
    for (unsigned int i = 0; i < gArticulationPtrBuffer.size(); i++)
    {
      gArticulationPtrBuffer[i]->solve_fk();
      gArticulationPtrBuffer[i]->gripper->set_global_pose();
    }
#endif

  gRoot = urdf_model.getRoot()->name;

  gJointSpeedScale->attach(std::function<void(PxReal)>([](PxReal scale)
  {
    for (auto it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      it->second.update_state_bounds(scale);
    }
  }));

#if !TF_SUBGROUPS
  gGripperAttachmentScale->attach(std::function<void(PxReal)>([](PxReal scale)
  {
    for (auto it : gArticulationPtrBuffer)
    {
      it->gripper->scale_attachment(scale);
    }
  }));

  gGripperDriveParams->attach(std::function<void(std::pair<PxReal, PxReal>)>([](std::pair<PxReal, PxReal> params)
  {
    for (auto it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it)
    {
      it->second.set_drive_params(params.first, params.second);
    }
  }));
#endif
  gJointPtrs = new std::map<std::string, boost::variant<SimJointData*, SimRevoluteJoint*>>();

  for (auto it = gJointsData->begin(); it != gJointsData->end(); ++it)
  {
    gJointPtrs->emplace(it->first, &it->second);
  }
  for (auto it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it)
  {
    it->second.id_offset(gJointsData->size());
    gJointPtrs->emplace(it->first, &it->second);
  }


  rIsValid.data = true;

  rJointState.name.resize(gJointPtrs->size());
  rJointState.position.resize(gJointPtrs->size());
  rJointState.velocity.resize(gJointPtrs->size());
  rJointState.effort.resize(gJointPtrs->size());

  for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
  {
    boost::apply_visitor([&](auto&& joint) {rJointState.name[joint->id] = it->first;}, it->second);
  }

  rPose.points.resize(1);
  rSimulationData.data.resize(8);

  gScene->setSceneQueryUpdateMode(PxSceneQueryUpdateMode::eBUILD_DISABLED_COMMIT_DISABLED);

  RCLCPP_INFO_STREAM(node->get_logger(), "\033[1;32mInitialized simulation! Time step: " << gDt << " s (horizon: " << gParams->horizon << " s)\033[0m");
  
  return true;
}

#endif // SIM_INIT_H
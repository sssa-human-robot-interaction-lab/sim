#ifndef SIM_INIT_H
#define SIM_INIT_H

#include "SimInitPhysics.hpp"
#include "SimParseURDF.hpp"
#include "SimROS.hpp"

bool SimInit(ros::NodeHandle nh, PxReal rate_hz, float horizon, std::vector<int> cpus = {})
{

  gDt = 1.f/rate_hz;

  int N = horizon/gDt;

	gOcp = new LinearMassController(horizon, N);
  
  initPhysics(cpus);

  urdf::Model urdf_model;
  if(!urdf_model.initParam("robot_description"))
  {
    ROS_ERROR_STREAM("Failed to retrieve robot_descritpion");
    return false;
  }

  ROS_INFO_STREAM("Found robot description: " << urdf_model.getName());

  std::string srdf_string;
  if(!nh.getParam(ros::names::resolve("robot_description_semantic"), srdf_string))
  {
    ROS_ERROR_STREAM("Failed to retrieve robot_description_semantic");
    return false;
  }

  srdf::Model srdf_model;
  srdf_model.initString(urdf_model, srdf_string);

  ROS_INFO_STREAM("Found robot semantic description: " << srdf_model.getName());
  
  std::string fixed_frame;
  if(!nh.getParam("fixed_frame", fixed_frame))
  {
    ROS_ERROR_STREAM("Failed to retrieve fixed_frame");
    return false;
  }

  std::vector<std::string> fixed_frames = SimGetEndEffectors(fixed_frame);

  std::string end_effector;
  if(!nh.getParam("end_effector", end_effector))
  {
    ROS_ERROR_STREAM("Failed to retrieve end_effector");
    return false;
  }

  std::vector<std::string> end_effectors = SimGetEndEffectors(end_effector);

  std::string root_frame;
  if(fixed_frames.size() != 1)
  {
    if(!nh.getParam("root_frame", root_frame))
    {
      ROS_ERROR_STREAM("Failed to retrieve root_frame");
      return false;
    }
  }
  else
  {
    root_frame = fixed_frame;
  }

  if(urdf_model.getLink(root_frame) == nullptr)
  {
    ROS_ERROR_STREAM("Root frame link '" << root_frame << "' not found in URDF");
    return false;
  }
  ROS_INFO_STREAM("Using root frame: " << root_frame);

  if(fixed_frames.size() != end_effectors.size())
  {
    if(fixed_frames.size() == 1)
    {
      fixed_frames.resize(end_effectors.size(), fixed_frames[0]);
    }
    else
    {
      ROS_ERROR_STREAM("Number of fixed frames and end effectors must be equal or fixed frames must be 1");
      return false;
    }
  }

  for (auto it = fixed_frames.begin(); it != fixed_frames.end(); ++it)
  {
    if(urdf_model.getLink(*it) == nullptr)
    {
      ROS_ERROR_STREAM("Fixed frame link '" << fixed_frame << "' not found in URDF");
      return false;
    }
    ROS_INFO_STREAM("Found fixed frame: " << *it);
  }

  for( auto it = end_effectors.begin(); it != end_effectors.end(); ++it)
  {
    if(urdf_model.getLink(*it) == nullptr)
    {
      ROS_ERROR_STREAM("End effector link '" << *it << "' not found in URDF");
      return false;
    }
    ROS_INFO_STREAM("Found end effector: " << *it);
  }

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

  SimParseSRDF(urdf_model, srdf_model, fixed_frames, end_effectors, all_chain_links);

  ROS_WARN_STREAM("Building simulation scene, this may take a while...");

  std::map<std::string, PxRigidActor*> rigid_actors_map;
  rigid_actors_map[urdf_model.getRoot()->name] = gPhysics->createRigidStatic(PxTransform(PxIdentity));
  for (unsigned int i = 0; i < other_links.size(); i++)
  {
    SimInsertOtherLink(other_links[i], rigid_actors_map);  
  }

  gArticulationPtrBuffer.resize(end_effectors.size());

  for (unsigned int i = 0; i < chain_links.size(); ++i)
  {
    
    gArticulation = gPhysics->createArticulationReducedCoordinate();
    gArticulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
    gArticulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, false);
  
    std::vector<urdf::LinkConstSharedPtr> chain = chain_links[i];
    fixed_frame = fixed_frames[i];
    end_effector = end_effectors[i];
    
    std::map<std::string, PxArticulationLink*> link_map;
    if(chain.front()->getParent() != nullptr)
    {
      link_map[chain.front()->name] = gArticulation->createLink(NULL, 
      rigid_actors_map[chain.front()->getParent()->name]->getGlobalPose()* PxTransform(
        PxVec3(
          chain.front()->parent_joint->parent_to_joint_origin_transform.position.x,
          chain.front()->parent_joint->parent_to_joint_origin_transform.position.y,
          chain.front()->parent_joint->parent_to_joint_origin_transform.position.z
        ),
        PxQuat(
          chain.front()->parent_joint->parent_to_joint_origin_transform.rotation.x,
          chain.front()->parent_joint->parent_to_joint_origin_transform.rotation.y,
          chain.front()->parent_joint->parent_to_joint_origin_transform.rotation.z,
          chain.front()->parent_joint->parent_to_joint_origin_transform.rotation.w
        )
      ));
    }
    else
    {
      link_map[chain.front()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));
    }
    SimInsertChainLinkShape(chain.front(), link_map);
    for (unsigned int i = 0; i < chain.size(); i++)
    {
      SimInsertChainLink(chain[i], link_map);  
    }
    
    for (unsigned int j = 0; j < subgroup_links[i].size(); j++)
    {
      SimInsertSubgroupLink(subgroup_links[i][j], link_map, chain_links[i]);
    }
    gScene->addArticulation(*gArticulation);
    gArticulationPtrBuffer[i] = new SimArticulationData(i, gArticulation, link_map[end_effector], fixed_frame, gJointsData->size());
  }   

  gRoot = urdf_model.getRoot()->name;

  double x_lo[NX] = {0.0};
  double x_up[NX] = {0.0};
  double u_lo[NU] = {0.0};
  double u_up[NU] = {0.0};

  for (std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
  {
    x_lo[it->second.id] = gJoints->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).low;
    x_up[it->second.id] = gJoints->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).high;
    x_lo[it->second.id+LINEAR_MASS_NU] = -gJoints->at(it->first)->getMaxJointVelocity();
    x_up[it->second.id+LINEAR_MASS_NU] = gJoints->at(it->first)->getMaxJointVelocity();
    u_lo[it->second.id] = -gJoints->at(it->first)->getDriveParams(PxArticulationAxis::eSWING2).maxForce;
    u_up[it->second.id] = gJoints->at(it->first)->getDriveParams(PxArticulationAxis::eSWING2).maxForce;
  }

  gOcp->set_state_bounds(x_lo, x_up);
  gOcp->set_control_bounds(u_lo, u_up);

  rJointState.name.resize(gJointsData->size());
  rJointState.position.resize(gJointsData->size());
  rJointState.velocity.resize(gJointsData->size());
  rJointState.effort.resize(gJointsData->size());

  for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
  {
    rJointState.name[it->second.id] = it->first;
  }

  rPose.points.resize(1);
  rSimulationData.data.resize(8);

  ROS_INFO_STREAM("Initialized simulation! Time step: " << gDt << " s (horizon: " << gOcp->horizon() << " s)");

  return true;
}

#endif // SIM_INIT_H
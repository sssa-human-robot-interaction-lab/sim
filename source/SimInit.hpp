#ifndef SIM_INIT_H
#define SIM_INIT_H

#include "px/SnippetPhysicsRender.hpp"

#include "SimParseURDF.hpp"
#include "SimROS.hpp"

bool SimInit(ros::NodeHandle nh)
{
  
  initPhysics(true);

  gScene->lockWrite();
	gScene->lockRead();

  gArticulation = gPhysics->createArticulationReducedCoordinate();
  gArticulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
  gArticulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, false);
  gArticulation->setSolverIterationCounts(1,8);

  std::string fixed_frame;
  if(!nh.getParam("fixed_frame", fixed_frame))
  {
    ROS_ERROR_STREAM("Failed to retrieve fixed_frame");
    return false;
  }

  ROS_INFO_STREAM("Found fixed frame: " <<  fixed_frame);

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
  
  sim::SimParseSRDF(urdf_model, srdf_model);
  
  std::string end_effector;
  if(!nh.getParam("end_effector", end_effector))
  {
    ROS_ERROR_STREAM("Failed to retrieve end_effector");
    return false;
  }

  ROS_INFO_STREAM("Found end-effector: " << end_effector);

  std::vector<urdf::LinkConstSharedPtr> chain_links = sim::SimGetChainLinks(urdf_model, fixed_frame, end_effector);

  std::vector<urdf::LinkConstSharedPtr> other_links = sim::SimGetOtherLinks(urdf_model, chain_links, fixed_frame);

  std::map<std::string, PxRigidActor*> rigid_actors_map;
  if(urdf_model.getRoot()->name != fixed_frame)
  {
    rigid_actors_map[urdf_model.getRoot()->name] = gPhysics->createRigidStatic(PxTransform(PxIdentity));
  }
  for (unsigned int i = 0; i < other_links.size(); i++)
  {
    sim::SimInsertOtherLink(other_links[i], rigid_actors_map, fixed_frame);  
  }

  std::map<std::string, PxArticulationLink*> link_map;
  if(chain_links.front()->getParent() != nullptr)
  {
    link_map[chain_links.front()->name] = gArticulation->createLink(NULL, 
    rigid_actors_map[chain_links.front()->getParent()->name]->getGlobalPose()* PxTransform(
      PxVec3(
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.position.x,
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.position.y,
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.position.z
      ),
      PxQuat(
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.rotation.x,
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.rotation.y,
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.rotation.z,
        chain_links.front()->parent_joint->parent_to_joint_origin_transform.rotation.w
      )
    ));
  }
  else
  {
    link_map[chain_links.front()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));
  }
  sim::SimInsertChainLinkShape(chain_links.front(), link_map, true);
  for (unsigned int i = 0; i < chain_links.size(); i++)
  {
    sim::SimInsertChainLink(chain_links[i], link_map, fixed_frame);  
  }

  gScene->addArticulation(*gArticulation);
  gCache = gArticulation->createCache();
  gLink = link_map[end_effector];
  gRoot = urdf_model.getRoot()->name;
  *gFixedFrameTransform = link_map[fixed_frame]->getGlobalPose();
  *gLinkMap = link_map; 

  gOperationalSpace = new SimOperationalSpace(gArticulation->getDofs());
  gCoefficients = new SimCoefficients();
  gTargetPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);
  gPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);
  gTwist = new PxSpatialVelocity();
	gSeparationsFilter = new SimMovingAverageFilter(50);
  gTimeStepMsec = new std::queue<float>();

  gScene->unlockRead();
  gScene->unlockWrite();

  return true;
}

#endif // SIM_INIT_H
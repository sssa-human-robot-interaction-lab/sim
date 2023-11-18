#ifndef SIM_INIT_H
#define SIM_INIT_H

#include "px/SnippetPhysicsRender.hpp"

#include "SimParseURDF.hpp"
#include "SimROS.hpp"

bool SimInit(ros::NodeHandle nh)
{
  initPhysics(true);

  gArticulation = gPhysics->createArticulationReducedCoordinate();
  gArticulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
  gArticulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);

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
  rigid_actors_map[urdf_model.getRoot()->name] = gPhysics->createRigidStatic(PxTransform(PxIdentity));
  for (unsigned int i = 0; i < other_links.size(); i++)
  {
    sim::SimInsertOtherLink(other_links[i], rigid_actors_map, fixed_frame);  
  }

  std::map<std::string, PxArticulationLink*> link_map;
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
  for (unsigned int i = 0; i < chain_links.size(); i++)
  {
    sim::SimInsertChainLink(chain_links[i], link_map);  
  }

  gScene->addArticulation(*gArticulation);

  gCache = gArticulation->createCache();

  *gLinkMap = link_map; 

  gLink = link_map[end_effector];

  gCoefficients = new SimCoefficients();

  gTargetPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);
  
  gPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);
  gTwist = new PxSpatialVelocity();

	gSeparationsFilter = new LowPassFilter(50);

  gTimeStepMsec = new std::queue<float>();

  dynamic_reconfigure::Server<sim::SimControlConfig> server;
  dynamic_reconfigure::Server<sim::SimControlConfig>::CallbackType f;
  f = boost::bind(&sim::SimROSConfigCallback, _1, _2);
  server.setCallback(f);

  ros::Subscriber sub = nh.subscribe<geometry_msgs::Pose>("target_pose", 1, sim::SimROSPoseCallback);
  ros::Subscriber wsub = nh.subscribe<geometry_msgs::Wrench>("target_wrench", 1, sim::SimROSWrenchCallback);
  ros::Subscriber tsub = nh.subscribe<geometry_msgs::PoseStamped>("throws", 1, sim::SimROSRvizThrowCallback);

  ros::Publisher jpub = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
  ros::Publisher epub = nh.advertise<cartesian_control_msgs::CartesianTrajectoryPoint>("pose", 1);
  ros::Publisher mpub = nh.advertise<std_msgs::Float64MultiArray>("material", 1);
  ros::Publisher vpub = nh.advertise<visualization_msgs::MarkerArray>("throw_markers", 10, true);

  ros::Timer timer = nh.createTimer(ros::Duration(0.01), boost::bind(sim::SimROSTimerCallback, _1, jpub, epub, mpub));
  ros::Timer vtimer = nh.createTimer(ros::Duration(0.03), boost::bind(sim::SimROSVisualizationTimerCallback, _1, vpub));
  
  ros::AsyncSpinner spinner(4);
  spinner.start();

  return true;
}

#endif // SIM_INIT_H
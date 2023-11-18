// #define RENDER_SNIPPET

#include <thread>

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{

  ros::init(argc, argv, "sim");
  ros::NodeHandle nh("~");

  initPhysics(true);

  gArticulation = gPhysics->createArticulationReducedCoordinate();
  gArticulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);
  gArticulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);

  std::string fixed_frame;
  nh.getParam(nh.resolveName("fixed_frame"), fixed_frame);

  urdf::Model urdf_model;
  urdf_model.initParam(nh.resolveName("robot_description"));

  std::string srdf_string;
  nh.getParam(nh.resolveName("robot_description_semantic"), srdf_string);

  srdf::Model srdf_model;
  srdf_model.initString(urdf_model, srdf_string);
  
  sim::SimParseSRDF(urdf_model, srdf_model);
  
  std::string end_effector = urdf_model.getLink("ee_link")->getParent()->name;

  std::vector<urdf::LinkConstSharedPtr> chain_links = sim::SimGetChainLinks(urdf_model, fixed_frame, end_effector);

  std::vector<urdf::LinkConstSharedPtr> other_links = sim::SimGetOtherLinks(urdf_model, chain_links, fixed_frame);

  std::map<std::string, PxRigidActor*> rigid_actors_map;
  rigid_actors_map["world"] = gPhysics->createRigidStatic(PxTransform(PxIdentity));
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

  ros::Subscriber sub = nh.subscribe<geometry_msgs::Pose>("/sim/target_pose", 1, sim::SimROSPoseCallback);
  ros::Subscriber wsub = nh.subscribe<geometry_msgs::Wrench>("/sim/target_wrench", 1, sim::SimROSWrenchCallback);
  ros::Subscriber tsub = nh.subscribe<geometry_msgs::PoseStamped>("/sim/throws", 1, sim::SimROSRvizThrowCallback);

  ros::Publisher jpub = nh.advertise<sensor_msgs::JointState>("/sim/joint_states", 1);
  ros::Publisher epub = nh.advertise<cartesian_control_msgs::CartesianTrajectoryPoint>("/sim/pose", 1);
  ros::Publisher mpub = nh.advertise<std_msgs::Float64MultiArray>("/sim/material", 1);
  ros::Publisher vpub = nh.advertise<visualization_msgs::MarkerArray>("/sim/throw_markers", 10, true);

  ros::Timer timer = nh.createTimer(ros::Duration(0.01), boost::bind(sim::SimROSTimerCallback, _1, jpub, epub, mpub));
  ros::Timer vtimer = nh.createTimer(ros::Duration(0.03), boost::bind(sim::SimROSVisualizationTimerCallback, _1, vpub));
  
  ros::AsyncSpinner spinner(4);
  spinner.start();

  std::thread th(sim::SimROSOk);

  snippetMain(argc, argv);

  th.join();

  return 0;

}

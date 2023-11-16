// #define RENDER_SNIPPET
#define BOX_MARKER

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

  urdf::Model urdf_model;
  urdf_model.initParam(nh.resolveName("robot_description"));

  std::string srdf_string;
  nh.getParam(nh.resolveName("robot_description_semantic"), srdf_string);

  srdf::Model srdf_model;
  srdf_model.initString(urdf_model, srdf_string);
  
  sim::SimParseSRDF(urdf_model, srdf_model);

  std::string fixed_frame;
  std::string end_effector;

  if(!nh.getParam(nh.resolveName("fixed_frame"), fixed_frame))
    ROS_ERROR("No fixed frame specified");

  if(!nh.getParam(nh.resolveName("end_effector"), end_effector))
    ROS_ERROR("No end effector specified");

  std::vector<urdf::LinkConstSharedPtr> links = sim::SimGetChainLinks(urdf_model, fixed_frame, end_effector);

  std::vector<urdf::LinkConstSharedPtr> other_links = sim::SimGetOtherLinks(urdf_model);
  std::map<std::string, PxRigidActor*> rigid_actors_map;
  for (unsigned int i = 0; i < other_links.size(); i++)
  {
    sim::SimInsertOtherLink(other_links[i], rigid_actors_map);  
  }

  std::map<std::string, PxArticulationLink*> link_map;
  link_map[urdf_model.getRoot()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));
  for (unsigned int i = 0; i < links.size(); i++)
  {
    sim::SimInsertChainLink(links[i], link_map);  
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

#ifdef BOX_MARKER

  PxShape* shape = gPhysics->createShape(PxBoxGeometry(0.1f, 0.1f, 0.1f), *gMaterial);
  shape->setSimulationFilterData(PxFilterData(0,0,31,0));
  PxTransform foo(PxVec3(0.f,0.8f,0.f), PxQuat(1.f));
  PxRigidStatic* box = gPhysics->createRigidStatic(foo);
  box->attachShape(*shape);
  box->setName("box");
  gScene->addActor(*box);

  ros::Publisher pub = nh.advertise<visualization_msgs::Marker>("/sim/box_marker", 10, true);
  
  pub.publish(sim::SimBoxMarker(*box, 0.2f, fixed_frame.c_str()));

#endif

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

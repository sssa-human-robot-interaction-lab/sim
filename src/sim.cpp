// #define RENDER_SNIPPET

#include <thread>

#include "../source/SimAPI.h"

int main(int argc, char ** argv)
{

  ros::init(argc, argv, "sim_node");
  ros::NodeHandle nh;

  initPhysics(true);

  gArticulation = gPhysics->createArticulationReducedCoordinate();
  gArticulation->setArticulationFlag(PxArticulationFlag::eFIX_BASE, true);

  urdf::Model model;
  model.initFile("../resources/urdf/robot.urdf");
  
  sim::SimParseSRDF(model, "../resources/urdf/robot.srdf");

  std::vector<urdf::LinkSharedPtr> links;
  model.getLinks(links);

  std::map<std::string, PxArticulationLink*> link_map;
  link_map[model.getRoot()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));

  for (unsigned int i = 0; i < links.size(); i++)
  {
    sim::SimInsertLink(links[i], link_map);  
  }

  gScene->addArticulation(*gArticulation);

  gLink = link_map["tool0"];

  gPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);

  ros::Subscriber sub = nh.subscribe<geometry_msgs::Pose>("/sim/pose", 1, sim::SimROSPoseCallback);

  ros::Publisher pub = nh.advertise<sensor_msgs::JointState>("/sim/joint_states", 1);

  ros::Timer timer = nh.createTimer(ros::Duration(0.01), boost::bind(sim::SimROSTimerCallback, _1, pub));
  
  ros::AsyncSpinner spinner(1);
  spinner.start();

  std::thread th(sim::SimROSOk);

  snippetMain(argc, argv);

  th.join();

  return 0;

}

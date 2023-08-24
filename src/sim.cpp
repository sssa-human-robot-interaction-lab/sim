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
  gArticulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, false);

  urdf::Model model;
  model.initFile("/home/penzo/sim/resources/urdf/robot.urdf");
  
  sim::SimParseSRDF(model, "/home/penzo/sim/resources/urdf/robot.srdf");

  std::vector<urdf::LinkConstSharedPtr> links = sim::SimGetChainLinks(model, "base_link", "tool0");

  std::map<std::string, PxArticulationLink*> link_map;
  link_map[model.getRoot()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));

  for (unsigned int i = 0; i < links.size(); i++)
  {
    sim::SimInsertLink(links[i], link_map);  
  }

  gScene->addArticulation(*gArticulation);

  gCache = gArticulation->createCache();

  gLink = link_map["tool0"];

  gCoefficients = new SimCoefficients();

  gTargetPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);
  gPose = new PxTransform(gLink->getGlobalPose().p, gLink->getGlobalPose().q);

  gTwist = new PxSpatialVelocity();
  
  std::vector<urdf::LinkSharedPtr> full_links;
  model.getLinks(full_links);

  for (unsigned int i = 0; i < full_links.size(); i++)
  {
    if(link_map.find(full_links[i]->name) != link_map.end())
    {
      continue;
    }

    if(full_links[i]->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = full_links[i]->collision->geometry;
      if (geom->type == urdf::Geometry::BOX)
      {
        urdf::BoxSharedPtr box = std::dynamic_pointer_cast<urdf::Box>(geom);
        PxShape* shape = gPhysics->createShape(PxBoxGeometry(box->dim.x/2.0f, box->dim.y/2.0f, box->dim.z/2.0f), *gMaterial);
        shape->setSimulationFilterData(PxFilterData(0,0,31,0));
        shape->setContactOffset(0.1f);
        shape->setRestOffset(0.002f);
        PxRigidStatic* body = gPhysics->createRigidStatic(PxTransform(
          PxVec3(full_links[i]->parent_joint->parent_to_joint_origin_transform.position.x, 
          full_links[i]->parent_joint->parent_to_joint_origin_transform.position.y, 
          full_links[i]->parent_joint->parent_to_joint_origin_transform.position.z),
          PxQuat(full_links[i]->parent_joint->parent_to_joint_origin_transform.rotation.x,
          full_links[i]->parent_joint->parent_to_joint_origin_transform.rotation.y,
          full_links[i]->parent_joint->parent_to_joint_origin_transform.rotation.z,
          full_links[i]->parent_joint->parent_to_joint_origin_transform.rotation.w)
          ));
        body->attachShape(*shape);
        body->setName(full_links[i]->name.c_str());
        gScene->addActor(*body);

      }
    }    
  }

  dynamic_reconfigure::Server<sim::SimControlConfig> server;
  dynamic_reconfigure::Server<sim::SimControlConfig>::CallbackType f;

  f = boost::bind(&sim::SimControlCallback, _1, _2);
  server.setCallback(f);

  ros::Subscriber sub = nh.subscribe<geometry_msgs::Pose>("/sim/target_pose", 1, sim::SimROSPoseCallback);

  ros::Publisher jpub = nh.advertise<sensor_msgs::JointState>("/sim/joint_states", 1);

  ros::Publisher wpub = nh.advertise<geometry_msgs::WrenchStamped>("/sim/wrench", 1);

  ros::Publisher epub = nh.advertise<cartesian_control_msgs::CartesianTrajectoryPoint>("/sim/pose", 1);

  ros::Publisher spub = nh.advertise<std_msgs::Float64MultiArray>("/sim/joint_limits", 1);

  ros::Timer timer = nh.createTimer(ros::Duration(0.01), boost::bind(sim::SimROSTimerCallback, _1, jpub, epub, wpub, spub));
  
  ros::AsyncSpinner spinner(1);
  spinner.start();

  std::thread th(sim::SimROSOk);

  snippetMain(argc, argv);

  th.join();

  return 0;

}

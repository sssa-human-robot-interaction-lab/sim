// #define RENDER_SNIPPET

#include <thread>

#include "../source/SimInit.hpp"

int main(int argc, char ** argv)
{

  ros::init(argc, argv, "sim");
  ros::NodeHandle nh("~");

  SimInit(nh);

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

  std::thread th(sim::SimROSOk);

  snippetMain(argc, argv);

  th.join();

  return 0;

}

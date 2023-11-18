// #define RENDER_SNIPPET

#include <thread>

#include "../source/SimInit.hpp"

int main(int argc, char ** argv)
{

  ros::init(argc, argv, "sim");
  ros::NodeHandle nh("~");

  SimInit(nh);

  std::thread th(sim::SimROSOk);

  snippetMain(argc, argv);

  th.join();

  return 0;

}

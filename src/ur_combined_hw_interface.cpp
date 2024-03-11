#include <ros/ros.h>
#include <controller_manager/controller_manager.h>
#include <combined_robot_hw/combined_robot_hw.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ur_combined_hw");

  ros::AsyncSpinner spinner(2);
  spinner.start();

  ros::NodeHandle nh;
  combined_robot_hw::CombinedRobotHW hw;
  bool init_success = hw.init(nh, nh);

  if (!init_success)
  {
    ROS_ERROR("Failed to initialize the hardware interface");
    return 1;
  }
  
  controller_manager::ControllerManager cm(&hw, nh);

  ros::Duration period(0.002);

  while (ros::ok())
  {
    hw.read(ros::Time::now(), period);
    cm.update(ros::Time::now(), period);
    hw.write(ros::Time::now(), period);
    period.sleep();
  }
}


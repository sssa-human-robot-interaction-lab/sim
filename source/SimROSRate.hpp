#ifndef SIM_ROS_RATE_HPP
#define SIM_ROS_RATE_HPP

#include <ros/ros.h>

namespace sim

{

  struct SimROSRate
    {
      SimROSRate(float loop_hz)
      {
        nsec = ros::Duration().fromNSec(1e9/loop_hz);
        nsec_busy_wait = ros::Duration().fromNSec(0.5f*1e6); // 0.5 ms
      }
      
      void start()
      {
        deadline = ros::Time::now() + nsec - nsec_busy_wait;
      }

      void sleep()
      {
        wait = deadline - ros::Time::now();
        wait.sleep();

        error = ros::Time::now() - deadline;

        deadline = ros::Time::now() + nsec_busy_wait - error;
        while (ros::Time::now() < deadline)
        {
          usleep(1);
        }

        start();
      }
      
      ros::Time deadline;
      ros::Duration nsec;
      ros::Duration nsec_busy_wait;
      ros::Duration wait;
      ros::Duration error;
    };

} // namespace sim
#endif // SIM_ROS_RATE_HPP
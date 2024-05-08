#ifndef SIM_ROS_RATE_HPP
#define SIM_ROS_RATE_HPP

#include <ros/ros.h>

namespace sim

{

  struct SimROSRate
    {
      SimROSRate(float loop_hz, float msec_busy_wait = 0.5f)
      {
	      zero = ros::Duration(0);
        nsec = ros::Duration().fromNSec(1e9/loop_hz);
        nsec_busy_wait = ros::Duration().fromNSec(msec_busy_wait*1e6);
      }

      void start()
      {
        deadline = ros::Time::now() + nsec - nsec_busy_wait;
      }

      bool sleep()
      {

        wait = deadline - ros::Time::now();
        
        if(wait < zero)
        {
          start();
          return false;
        }
        wait.sleep();

        error = ros::Time::now() - deadline;

        deadline = ros::Time::now() + nsec_busy_wait - error;
        while (ros::Time::now() < deadline)
        {
          usleep(1);
        }

        start();

	      return true;
      }

      ros::Duration zero;
      ros::Time deadline;
      ros::Duration nsec;
      ros::Duration nsec_busy_wait;
      ros::Duration wait;
      ros::Duration error;
    };

} // namespace sim
#endif // SIM_ROS_RATE_HPP

#ifndef SIM_API_H
#define SIM_API_H

#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/JointState.h>

namespace sim
{

  float SimLoopHz();

  void SimReset();

  void SimCleanupPhysics();

  bool SimAdvanceTimed();

  void SimROSInitSilent();

  bool SimROSCppInit();

  bool SimROSInit(ros::NodeHandle nh, ros::NodeHandle nh_private);

  void SimROSInitStack(ros::NodeHandle nh);

  void SimSetSpeedScale(float task_scale, float joint_scale);

  void SimSetNullSpaceGain(float gain);

  bool SimSetHomeNamed(std::vector<std::string> name, std::vector<double> position);

  bool SimSetHome(std::vector<float> position);

  void SimAddObstacle(geometry_msgs::TransformStamped transform);

  void SimAddDynamicObstacle(geometry_msgs::TransformStamped transform, geometry_msgs::Vector3 velocity, float radius);

  void SimSetTargetPose(geometry_msgs::TransformStamped transform);

  sensor_msgs::JointState SimJointState();

  std::vector<std::string> SimJointNames();

  // HW Controller - ptr functions
  void SimArticulationPtrs(std::vector<void*>* articulation_ptrs);

  void SimApplyArticulationCache(void* articulation_ptr);

  uint8_t SimJointCacheId(void* articulation_ptr, std::string name);

  uint8_t SimArticulationDofs(void* articulation_ptr);

  void SimCacheJointPosition(void* articulation_ptr, uint8_t id, float position);

  void SimCacheJointVelocity(void* articulation_ptr, uint8_t id, float velocity);

  // HW Controller - non-ptr functions  
  bool SimStepTimed();
  
  uint8_t SimJointCount();
  
  uint8_t SimJointId(std::string name);
  
  bool SimHasJoint(std::string name);

  std::string SimJointName(uint8_t id);
  
  float SimJointVelocity(std::string name);

  void SimSetJointVelocity(std::string name, float velocity);

  void SimSetJointPosition(std::string name, float position);

  void SimSetJointLimits(std::string name, float min_position, float max_position);

  bool SimSimpleRevoluteJointType(std::string name);

  bool SimChainRevoluteJointType(std::string name);

  void SimApplyJointPosition(std::string name);

  void SimApplyJointVelocity(std::string name);

} // namespace sim

// Small C-API for Python benchmarking with ctypes
extern "C"
{
  struct joint_state_c
  {
    char name[100][64];
    float position[100];
    float velocity[100];
    float effort[100];
    int count;
    float solve_time;
  };

  struct joint_trajectory_c
  {
    joint_state_c points[1000];
  } joint_trajectory;

  joint_trajectory_c get_joint_trajectory()
  {
    return joint_trajectory;
  }

  bool advance_timed()
  {
    return sim::SimAdvanceTimed();
  }

  void reset()
  {
    sim::SimReset();
  }

  joint_state_c get_joint_state()
  {
    sensor_msgs::JointState js = sim::SimJointState();
    joint_state_c js_c;
    js_c.count = js.position.size();
    for(int i=0; i<js_c.count; i++)
    {
      snprintf(js_c.name[i], 64, "%s", js.name[i].c_str());
      js_c.position[i] = js.position[i];
      js_c.velocity[i] = js.velocity[i];
      js_c.effort[i] = js.effort[i];
    }
    js_c.solve_time = js.header.stamp.toSec();
    return js_c;
  }

  void set_joint_state(joint_state_c* js_c)
  {
    std::vector<std::string> name;
    std::vector<double> position;
    for(int i=0; i<js_c->count; i++)
    {
      name.push_back(std::string(js_c->name[i]));
      position.push_back(static_cast<double>(js_c->position[i]));
    }
    sim::SimSetHomeNamed(name, position);
  }

  void add_dynamic_obstacle(float px, float py, float pz, float vx, float vy, float vz, float radius)
  {
    geometry_msgs::TransformStamped transform;
    transform.transform.translation.x = px;
    transform.transform.translation.y = py;
    transform.transform.translation.z = pz;
    transform.transform.rotation.w = 1.0;
    geometry_msgs::Vector3 velocity;
    velocity.x = vx;
    velocity.y = vy;
    velocity.z = vz;
    sim::SimAddDynamicObstacle(transform, velocity, radius);
  }

  float loop_hz()
  {
    return sim::SimLoopHz();
  }

  bool ros_cpp_init()
  {
    return sim::SimROSCppInit();
  }

  void set_speed_scale(float task_scale, float joint_scale)
  {
    sim::SimSetSpeedScale(task_scale, joint_scale);
  }

  void set_null_space_gain(float gain)
  {
    sim::SimSetNullSpaceGain(gain);
  }

}

#endif // SIM_API_H
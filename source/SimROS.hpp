#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>

#include <tf/transform_listener.h>

#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/WrenchStamped.h>
#include <cartesian_control_msgs/CartesianTrajectory.h>

#include <dynamic_reconfigure/server.h>

#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <sim/SimControlConfig.h>
#include <sim/SimThrowsConfig.h>

#include "SimROSConversions.hpp"

namespace sim
{

  struct SimROSPublishers
  {
    SimROSPublishers(ros::NodeHandle& nh)
    {
      joint_states = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
      simulation_data = nh.advertise<std_msgs::Float64MultiArray>("simulation_data", 1);
      scene_markers = nh.advertise<visualization_msgs::MarkerArray>("scene_markers", 10, true);
      pose = new ros::Publisher[gArticulationPtrBuffer.size()];
      for(int i = 0; i < gArticulationPtrBuffer.size(); i++)
      {
        std::string name = "frame/" + gArticulationPtrBuffer[i]->name;
        pose[i] = nh.advertise<cartesian_control_msgs::CartesianTrajectory>(name, 1);
      }
    }
    ros::Publisher joint_states;
    ros::Publisher simulation_data;
    ros::Publisher scene_markers;
    ros::Publisher* pose;
  };

  void SimROSPoseCallback(const geometry_msgs::TransformStamped::ConstPtr& msg)
  {
    auto it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->name == msg->child_frame_id && data->fixed_frame == msg->header.frame_id;});
    if(it == gArticulationPtrBuffer.end())
    {
      it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->fixed_frame == msg->header.frame_id;});
      if(it == gArticulationPtrBuffer.end())
      {
        ROS_WARN_THROTTLE(5.0, "SimROSPoseCallback: invalid fixed frame '%s' for end-effector '%s'", msg->header.frame_id.c_str(), msg->child_frame_id.c_str());
        return;
      }
      ROS_WARN_THROTTLE(5.0, "SimROSPoseCallback: invalid end-effector '%s'", msg->child_frame_id.c_str());
      return;
    }
    PxU8 id = std::distance(gArticulationPtrBuffer.begin(), it);
    *gArticulationPtrBuffer[id]->target_pose = SimROSMsgToPx(msg->transform);
    *gArticulationPtrBuffer[id]->target_pose = (*gFixedFrameTransform)*(*gArticulationPtrBuffer[id]->target_pose);
  }

  void SimROSWrenchCallback(const geometry_msgs::Wrench::ConstPtr& msg)
  {
    *gWrench = SimROSMsgToPx(*msg);
  }

  void SimROSSetJointStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
  {
    for(int i = 0; i < msg->name.size(); i++)
    {
      auto it = gJointsData->find(msg->name[i]);
      if(it != gJointsData->end())
      {
        gJointsData->at(it->first).position_ptr = new PxReal(msg->position[i]);
      }
    }
  }

  void SimROSRvizThrowCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    float lo = -gThrowsCoefficients->separation;
    float hi = gThrowsCoefficients->separation;

    PxTransform pose = SimROSMsgToPx(msg->pose);
    for(float i = 0; i < gThrowsCoefficients->num; i = i + 1.f)
    {
      PxTransform add_pose = pose;
      float x = lo + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(hi-lo)));
      float y = lo + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(hi-lo)));
      float z = lo + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(hi-lo)));
      add_pose.p += pose.q.rotate(PxVec3(x,y,-0.5f - z));
      gThrowsAdd->push(add_pose);
    }

    ros::Duration(0.3f).sleep();
  }

  void SimROSObstacleCallback(const geometry_msgs::TransformStamped::ConstPtr& msg)
  {
    auto it = std::find_if(gObstacles->begin(), gObstacles->end(), 
      [&](std::pair<std::string, PxRigidDynamic*> data){return data.first == msg->child_frame_id;});
    if(it == gObstacles->end())
    {
      PxRigidDynamic* obstacle = gPhysics->createRigidDynamic(SimROSMsgToPx(msg->transform));
      obstacle->setMass(0.f);
      PxShape* shape = PxRigidActorExt::createExclusiveShape(*obstacle, PxSphereGeometry(0.1f), *gSoftMaterial);
      shape->setContactOffset(0.2f);
      gObstacles->emplace(msg->child_frame_id, obstacle);
      gObstaclesTransforms->emplace(msg->child_frame_id, (*gFixedFrameTransform)*SimROSMsgToPx(msg->transform));
      gObstaclesAdd->push(msg->child_frame_id);
    }
    else
    {
      gObstaclesTransforms->at(msg->child_frame_id) = (*gFixedFrameTransform)*SimROSMsgToPx(msg->transform);
    }
  }

  void SimROSMeshActorsCallback(const visualization_msgs::Marker::ConstPtr& msg)
  {

    if(msg->action == visualization_msgs::Marker::DELETEALL)
    {
      for(auto it : *gMeshActors)
      {
        gMeshActorsRemove->push(it.first);
      }
      return;
    }
    
    if(msg->mesh_resource.empty()) return;

    if(gMeshActors->find(msg->ns) != gMeshActors->end())
    {
      if(msg->action == visualization_msgs::Marker::DELETE)
      {
        gMeshActorsRemove->push(msg->ns);
        return;
      }

      if(msg->action == visualization_msgs::Marker::MODIFY || msg->action == visualization_msgs::Marker::ADD)
      {
#warning mesh_resource modify not implemented
        gMeshActorsModify->push(std::make_pair(msg->ns, SimROSMsgToPx(msg->pose)));
      }
      return;
    }
    std::string filename = SimGetMeshResource(msg->mesh_resource);
    std::string extension = filename.substr(filename.find_last_of(".") + 1);
    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);

    SimTriangleMeshData mesh_data(0.001f);

    if (extension == "dae")
    {
      SimGetColladaData(&mesh_data, filename.c_str(), msg->scale);
    }
    else if (extension == "stl")
    {
      SimGetSTLData(&mesh_data, filename.c_str(), msg->scale);
    }
    else
    {
      ROS_ERROR("Unsupported mesh format: %s", filename.c_str());
    }

#ifdef DYNAMIC_ACTORS
    gMeshActors->emplace(msg->ns, gPhysics->createRigidDynamic(SimROSMsgToPx(msg->pose)));
    gMeshActors->at(msg->ns)->setName(msg->ns.c_str());
    lockActor(gMeshActors->at(msg->ns));
#else
    gMeshActors->emplace(msg->ns, gPhysics->createRigidStatic(SimROSMsgToPx(msg->pose)));
#endif

    gMeshActorsData->emplace(msg->ns, SimMeshActorData(msg->mesh_resource, SimROSMsgToPx(msg->pose)));

    PxTriangleMesh* pxmesh = PxCreateTriangleMesh(gCooking->getParams(), SimCreateTriangleMeshDesc(&mesh_data), gPhysics->getPhysicsInsertionCallback());
    PxRigidActorExt::createExclusiveShape(*gMeshActors->at(msg->ns), PxTriangleMeshGeometry(pxmesh), *gGraspMaterial);
    
    gMeshActorsAdd->push(msg->ns);
  }

  void SimROSConfigCallback(sim::SimControlConfig &config, uint32_t level) 
  {  
    gCoefficients->gain = config.gain;
    gCoefficients->rotation = config.rotation;
    gCoefficients->damping = config.damping;
    gCoefficients->lambda = config.lambda;
    gCoefficients->wrench = config.wrench;
    gCoefficients->task = SimTask(config.task);
    gCoefficients->lock = SimLock(config.lock_mesh_actors);

    gGraspMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, !config.grasp_friction);
  }

  void SimROSThrowsConfigCallback(sim::SimThrowsConfig &config, uint32_t level) 
  {  
    gThrowsCoefficients->num = config.num;
    gThrowsCoefficients->separation = config.separation;
    gThrowsCoefficients->prec = config.prec;
    gThrowsCoefficients->speed = config.speed;
    gThrowsCoefficients->restitution = config.restitution;
    gThrowsCoefficients->damping = config.damping;
    gThrowsCoefficients->offset = config.offset;
  }

  void SimROSTimerCallback(const ros::TimerEvent& event, const SimROSPublishers* pub)
  {
    sensor_msgs::JointState joint_state;
    joint_state.header.stamp = ros::Time::now();
    joint_state.name.resize(gJointsData->size());
    joint_state.position.resize(gJointsData->size());
    joint_state.velocity.resize(gJointsData->size());
    joint_state.effort.resize(gJointsData->size());
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      joint_state.name[it->second.id] = it->first;
      joint_state.position[it->second.id] = it->second.position;
      joint_state.velocity[it->second.id] = it->second.velocity;
      joint_state.effort[it->second.id] = it->second.acceleration;
    }
    pub->joint_states.publish(joint_state);

    for(auto it : gArticulationPtrBuffer)
    {
      cartesian_control_msgs::CartesianTrajectoryPoint point;
      point.pose.position.x = it->pose->p.x;
      point.pose.position.y = it->pose->p.y;
      point.pose.position.z = it->pose->p.z;
      point.pose.orientation.x = it->pose->q.x;
      point.pose.orientation.y = it->pose->q.y;
      point.pose.orientation.z = it->pose->q.z;
      point.pose.orientation.w = it->pose->q.w;
      point.twist.linear.x = it->twist->linear.x;
      point.twist.linear.y = it->twist->linear.y;
      point.twist.linear.z = it->twist->linear.z;
      point.twist.angular.x = it->twist->angular.x;
      point.twist.angular.y = it->twist->angular.y;
      point.twist.angular.z = it->twist->angular.z;
      cartesian_control_msgs::CartesianTrajectory trajectory;
      trajectory.header.stamp = ros::Time::now();
      trajectory.header.frame_id = gRoot;
      trajectory.controlled_frame = it->name;
      trajectory.points.push_back(point);
      pub->pose[it->id].publish(trajectory);
    }

    std_msgs::Float64MultiArray simulation_data;
    simulation_data.data = 
    {
      gSeparationRaw,
      gSeparationInv,
      gSeparationsFilter->get(),
      -gMaterial->getRestitution(),
      gMaterial->getDamping(),
      gTimes->ik,
      gTimes->step_prep,
      gTimes->step,
      gTimes->px,
      gTimes->ocp,
      gTimes->actors,
      gTimes->fk,
      gTimes->total
    };
#warning remove gSeparationRaw
    gSeparationRaw = 1.f;

    pub->simulation_data.publish(simulation_data);
    
  }

  void SimROSVisualizationTimerCallback(const ros::TimerEvent& event, ros::Publisher& pub)
  {
    int i = 0;
    std::deque<PxTransform> throws = *gThrowsTransforms;
    std::deque<PxVec3> contacts;
    std::copy(gContacts->begin(), gContacts->end(), std::back_inserter(contacts));
    visualization_msgs::MarkerArray markers;
    while(throws.size() > 50) throws.pop_front();
    while(throws.size())
    {
      PxTransform pose = throws.front();
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = pose.p.x;
      marker.pose.position.y = pose.p.y;
      marker.pose.position.z = pose.p.z;
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.1f;
      marker.scale.y = 0.1f;
      marker.scale.z = 0.1f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.color.g = 1.f;
      marker.color.b = 1.f;
      marker.lifetime = ros::Duration(0.1f);
      markers.markers.push_back(marker);
      throws.pop_front();
      i++;
    }
    i = PX_MAX_U8;
    while(contacts.size())
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "contacts";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = contacts.front().x;
      marker.pose.position.y = contacts.front().y;
      marker.pose.position.z = contacts.front().z;
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      contacts.pop_front();
      i++;
    }
    i = 2*PX_MAX_U8;
    for(auto it : *gObstaclesTransforms)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = it.second.p.x;
      marker.pose.position.y = it.second.p.y;
      marker.pose.position.z = it.second.p.z;
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.09f;
      marker.scale.y = 0.09f;
      marker.scale.z = 0.09f;
      marker.color.a = 0.8f;
      marker.color.r = 0.f;
      marker.color.g = 0.f;
      marker.color.b = 1.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      i++;
    }
    i = 3*PX_MAX_U8;
    for (auto it : *gMeshActorsData)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "mesh_actors";
      marker.type = visualization_msgs::Marker::MESH_RESOURCE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position.x = it.second.origin.p.x;
      marker.pose.position.y = it.second.origin.p.y;
      marker.pose.position.z = it.second.origin.p.z;
      marker.pose.orientation.x = it.second.origin.q.x;
      marker.pose.orientation.y = it.second.origin.q.y;
      marker.pose.orientation.z = it.second.origin.q.z;
      marker.pose.orientation.w = it.second.origin.q.w;
      marker.scale.x = 0.001f;
      marker.scale.y = 0.001f;
      marker.scale.z = 0.001f;
      marker.color.a = 1.f;
      marker.color.r = 1.f;
      marker.mesh_resource = it.second.mesh_resource;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
    }
    pub.publish(markers);
  }

  void SimROSTfTimerCallback(const ros::TimerEvent& event, tf::TransformListener* listener)
  {
    for(std::map<std::string, SimLinkData>::iterator it = gSubgroupLinks->begin(); it != gSubgroupLinks->end(); ++it)
    {
      if(listener->canTransform(it->second.parent, it->first, ros::Time(0)))
      {
      tf::StampedTransform transform;
      listener->lookupTransform(it->second.parent, it->first, ros::Time(0), transform);
      it->second.transform.p.x = transform.getOrigin().x();
      it->second.transform.p.y = transform.getOrigin().y();
      it->second.transform.p.z = transform.getOrigin().z();
      it->second.transform.q.x = transform.getRotation().x();
      it->second.transform.q.y = transform.getRotation().y();
      it->second.transform.q.z = transform.getRotation().z();
      it->second.transform.q.w = transform.getRotation().w();
      }
    }
  }

  struct SimROSDynamicReconfigure
  {
    SimROSDynamicReconfigure(ros::NodeHandle& nh)
    {
      dynamic_reconfigure::Server<sim::SimControlConfig>::CallbackType f1;
      f1 = boost::bind(&sim::SimROSConfigCallback, _1, _2);
      control_server = new dynamic_reconfigure::Server<sim::SimControlConfig>(ros::NodeHandle(nh, "sim_control"));
      control_server->setCallback(f1);
      dynamic_reconfigure::Server<sim::SimThrowsConfig>::CallbackType f2;
      f2 = boost::bind(&sim::SimROSThrowsConfigCallback, _1, _2);
      throws_server = new dynamic_reconfigure::Server<sim::SimThrowsConfig>(ros::NodeHandle(nh, "sim_throws"));
      throws_server->setCallback(f2);
    }
    dynamic_reconfigure::Server<sim::SimControlConfig>* control_server;
    dynamic_reconfigure::Server<sim::SimThrowsConfig>* throws_server;
  };

  struct SimROSSubscribers
  {
    SimROSSubscribers(ros::NodeHandle& nh)
    {
      pose = nh.subscribe<geometry_msgs::TransformStamped>("target_pose", 1, sim::SimROSPoseCallback);
      wrench = nh.subscribe<geometry_msgs::Wrench>("target_wrench", 1, sim::SimROSWrenchCallback);
      throws = nh.subscribe<geometry_msgs::PoseStamped>("throws", 1, sim::SimROSRvizThrowCallback);
      obstacles = nh.subscribe<geometry_msgs::TransformStamped>("obstacles", 1, sim::SimROSObstacleCallback);
      state = nh.subscribe<sensor_msgs::JointState>("set_joint_states", 1, sim::SimROSSetJointStateCallback);
      mesh_actors = nh.subscribe<visualization_msgs::Marker>("mesh_actors", 10, sim::SimROSMeshActorsCallback);
    }
    ros::Subscriber pose;
    ros::Subscriber wrench;
    ros::Subscriber throws;
    ros::Subscriber obstacles;
    ros::Subscriber state;
    ros::Subscriber mesh_actors;
  };

  struct SimROSTimers
  {
    SimROSTimers(ros::NodeHandle& nh, const SimROSPublishers* pub, float rate_hz = 30.f)
    {
      listener = new tf::TransformListener();
      update = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSTimerCallback, _1, pub));
      throws = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSVisualizationTimerCallback, _1, pub->scene_markers));
      tf = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSTfTimerCallback, _1, listener));
    }
    ros::Timer update;
    ros::Timer throws;
    ros::Timer tf;
    tf::TransformListener* listener;
  };

} // namespace sim

#endif // SIM_ROS_HPP
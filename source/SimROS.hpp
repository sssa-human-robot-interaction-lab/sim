#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <ros/ros.h>

#include <tf/transform_listener.h>

#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <cartesian_control_msgs/CartesianTrajectory.h>
#include <moveit_msgs/ContactInformation.h>
#include <geometry_msgs/TwistStamped.h>

#if USE_POSE_DELTA
  #include <std_srvs/Trigger.h>
#endif

#include <dynamic_reconfigure/server.h>

#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <sim/SimControlConfig.h>
#include <sim/SimGraspConfig.h>
#include <sim/SimThrowsConfig.h>

#include "SimROSConversions.hpp"

namespace sim
{

  static std_msgs::Bool rIsValid;
  static sensor_msgs::JointState rJointState;
  static cartesian_control_msgs::CartesianTrajectory rPose;
  static std_msgs::Float64MultiArray rSimulationData;

  struct SimROSPublishers
  {
    SimROSPublishers(ros::NodeHandle& nh)
    {
      is_valid = nh.advertise<std_msgs::Bool>("is_valid", 1, true);
      joint_states = nh.advertise<sensor_msgs::JointState>("joint_states", 1);
      px_joint_states = nh.advertise<sensor_msgs::JointState>("px_joint_states", 1);
      raw_joint_states = nh.advertise<sensor_msgs::JointState>("raw_joint_states", 1);
      near_joint_states = nh.advertise<sensor_msgs::JointState>("near_joint_states", 1);
      simulation_data = nh.advertise<std_msgs::Float64MultiArray>("simulation_data", 1);
      scene_markers = nh.advertise<visualization_msgs::MarkerArray>("scene_markers", 1, true);
      pose = new ros::Publisher[gArticulationPtrBuffer.size()];
      for(int i = 0; i < gArticulationPtrBuffer.size(); i++)
      {
        std::string name = "frame/" + gArticulationPtrBuffer[i]->name;
        pose[i] = nh.advertise<cartesian_control_msgs::CartesianTrajectory>(name, 1);
      }
#if COLLISION_INFO
      collision_info = nh.advertise<std_msgs::String>("collision_info", 1);
      msg_collision_info = new std_msgs::String();
#endif
#if CONTACT_INFO
      contact_info = nh.advertise<moveit_msgs::ContactInformation>("contact_info", 1);
      msg_contact_info = new moveit_msgs::ContactInformation();
#endif
      params = nh.advertise<std_msgs::String>("sim_params", 1, true);
    }

    void publish_params()
    {
      std::stringstream strstream;
      strstream << "loop_hz,substeps,horizon,contact_rest_offset\n" << gParams->loop_hz << "," << gParams->substeps << "," << gParams->horizon << "," << gParams->contact_rest_offset;
      std_msgs::String msg;
      msg.data = strstream.str();
      params.publish(msg);
    }

    ros::Publisher is_valid;
    ros::Publisher joint_states;
    ros::Publisher px_joint_states;
    ros::Publisher raw_joint_states;
    ros::Publisher near_joint_states;
    ros::Publisher simulation_data;
    ros::Publisher scene_markers;
    ros::Publisher* pose;
#if COLLISION_INFO
    ros::Publisher collision_info;
    std_msgs::String* msg_collision_info;
#endif
#if CONTACT_INFO
    ros::Publisher contact_info;
    moveit_msgs::ContactInformation* msg_contact_info;
#endif
    ros::Publisher params;
  };

  void SimROSJointStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
  {
    for(int i = 0; i < msg->name.size(); i++)
    {
      auto it = gRevoluteJoints->find(msg->name[i]);
      if(it != gRevoluteJoints->end())
      {
        gRevoluteJoints->at(it->first).target_position = msg->position[i];
      }
      else if (gJointsData->find(msg->name[i]) != gJointsData->end())
      {
        ROS_WARN_THROTTLE(5.0, "SimROSJointStateCallback: joint '%s' cannot be controlled with target joint angle", msg->name[i].c_str());
      }
      else
      {
        ROS_WARN_THROTTLE(5.0, "SimROSJointStateCallback: invalid joint '%s'", msg->name[i].c_str());
      }
    }
  }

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
#if USE_POSE_DELTA
    PxTransform delta_pose = SimROSMsgToPx(msg->transform);
    delta_pose.p = (*gArticulationPtrBuffer[id]->fixed_frame_transform).p + delta_pose.p;
    delta_pose.q = (delta_pose.q * (*gArticulationPtrBuffer[id]->fixed_frame_transform).q).getNormalized();
    *gArticulationPtrBuffer[id]->target_pose = (*gArticulationPtrBuffer[id]->fixed_root_transform)*delta_pose;
#else
    *gArticulationPtrBuffer[id]->target_pose = (*gArticulationPtrBuffer[id]->fixed_root_transform)*SimROSMsgToPx(msg->transform);
    gArticulationPtrBuffer[id]->twist_mode = SimEnabled::eOFF;
#endif  
  }

  void SimROSTwistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg)
  {
    auto it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->name == msg->header.frame_id;});
    if(it == gArticulationPtrBuffer.end())
    {
      ROS_WARN_THROTTLE(5.0, "SimROSTwistCallback: invalid end-effector '%s'", msg->header.frame_id.c_str());
      return;
    }
    PxU8 id = std::distance(gArticulationPtrBuffer.begin(), it);
    gArticulationPtrBuffer[id]->target_twist->linear = SimROSMsgToPx(msg->twist.linear);
    gArticulationPtrBuffer[id]->target_twist->angular = SimROSMsgToPx(msg->twist.angular);
    gArticulationPtrBuffer[id]->twist_mode = SimEnabled::eON;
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
      [&](std::pair<std::string, PxRigidStatic*> data){return data.first == msg->child_frame_id;});
    if(it == gObstacles->end())
    {
      PxRigidStatic* obstacle = gPhysics->createRigidStatic(SimROSMsgToPx(msg->transform));
      PxShape* shape = PxRigidActorExt::createExclusiveShape(*obstacle, PxSphereGeometry(0.1f), *gObstacleMaterial);
    	shape->setSimulationFilterData(PxFilterData(SimActorType::eTHROW, 0, 0, 0));
      shape->setContactOffset(gParams->contact_offset());
      shape->setRestOffset(gParams->contact_rest_offset);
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
#warning "TODO: mesh_resource modify not implemented (only pose modify)"
        gMeshActorsModify->push(std::make_pair(msg->ns, SimROSMsgToPx(msg->pose)));
      }
      return;
    }
    std::string filename = SimGetMeshResource(msg->mesh_resource);
    std::string extension = filename.substr(filename.find_last_of(".") + 1);
    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);

    SimTriangleMeshData mesh_data(HIGH_RES_SDF_SPACING);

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

#if DYNAMIC_ACTORS
    gMeshActors->emplace(msg->ns, gPhysics->createRigidDynamic(SimROSMsgToPx(msg->pose)));
    lockActor(gMeshActors->at(msg->ns));
#else
    gMeshActors->emplace(msg->ns, gPhysics->createRigidStatic(SimROSMsgToPx(msg->pose)));
#endif

    gMeshActors->at(msg->ns)->setName(msg->ns.c_str());

    PxTriangleMesh* pxmesh = PxCreateTriangleMesh(gCooking->getParams(), SimCreateTriangleMeshDesc(&mesh_data), gPhysics->getPhysicsInsertionCallback());
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*gMeshActors->at(msg->ns), PxTriangleMeshGeometry(pxmesh), *gGraspMaterial);
    
    shape->setSimulationFilterData(PxFilterData(SimActorType::eMESH,0,0,0));

    gMeshActorsData->emplace(msg->ns, SimMeshActorData(msg->mesh_resource, SimROSMsgToPx(msg->pose), SimROSMsgToPx(msg->scale)));
    gMeshActorsAdd->push(msg->ns);
  }

  void SimROSConfigCallback(sim::SimControlConfig &config, uint32_t level) 
  { 
    gJointSpeedScale->reconfigure(config.joint_scale);
    gGripperAttachmentScale->reconfigure(config.scale_attachment);
    gGripperDriveParams->reconfigure(std::make_pair(config.gripper_stiffness, config.gripper_damping));

    SimComputeGains(SimTask::eVELOCITY, gParams->horizon, &gCoefficients->gain, &gCoefficients->damping);
    gCoefficients->gain *= config.task_scale;
    gCoefficients->null_gain = config.null_gain;
  }

  void SimROSGraspConfigCallback(sim::SimGraspConfig &config, uint32_t level) 
  {  
    gGraspCoefficients->rotation = config.rotation;
    gGraspCoefficients->lock = SimEnabled(config.lock_mesh_actors);
    gGraspMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, !config.grasp_friction);
  }

  void SimROSThrowsConfigCallback(sim::SimThrowsConfig &config, uint32_t level) 
  {  
    gThrowsCoefficients->num = config.num;
    gThrowsCoefficients->separation = config.separation;
    gThrowsCoefficients->prec = config.prec;
    gThrowsCoefficients->speed = config.speed;
  }

  void SimROSTimerCallback(const ros::TimerEvent& event, const SimROSPublishers* pub)
  {
    rIsValid.data = gContacts->size() == 0;

    pub->is_valid.publish(rIsValid);

    rJointState.header.stamp = ros::Time::now();
    
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      rJointState.position[it->second.id] = it->second.position;
      rJointState.velocity[it->second.id] = it->second.velocity;
      rJointState.effort[it->second.id] = it->second.px_action;
    }
#if !TF_SUBGROUPS
    for(std::map<std::string, SimRevoluteJoint>::iterator it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it)
    {
      rJointState.position[it->second.id] = it->second.position;
      rJointState.velocity[it->second.id] = it->second.velocity;
      rJointState.effort[it->second.id] = 0.0;
    }
#endif
    pub->joint_states.publish(rJointState);

    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      rJointState.position[it->second.id] = it->second.px_position;
      rJointState.velocity[it->second.id] = it->second.px_velocity;
      rJointState.effort[it->second.id] = it->second.px_action;
    }
    pub->px_joint_states.publish(rJointState);

    rJointState.velocity.clear();
    rJointState.effort.clear();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      rJointState.position[it->second.id] = it->second.raw_position;
    }
    pub->raw_joint_states.publish(rJointState);

    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      rJointState.position[it->second.id] = it->second.near_position;
    }
    pub->near_joint_states.publish(rJointState);

    for(auto it : gArticulationPtrBuffer)
    {
      rPose.points[0].pose = SimPxToROSMsg<geometry_msgs::Pose>(*it->pose);
      rPose.points[0].twist = SimPxToROSMsg<geometry_msgs::Twist>(*it->twist);
      cartesian_control_msgs::CartesianTrajectory trajectory;
      rPose.header.stamp = ros::Time::now();
      rPose.header.frame_id = gRoot;
      rPose.controlled_frame = it->name;
      pub->pose[it->id].publish(rPose);
    }

#if COLLISION_INFO
    for(int i = 0; i < gCollisionMatrix->info.size(); i++)
    {
      pub->msg_collision_info->data = gCollisionMatrix->info.front();
      pub->collision_info.publish(*pub->msg_collision_info);
      gCollisionMatrix->info.pop();
    }
#endif

#if CONTACT_INFO
    pub->msg_contact_info->header.stamp = ros::Time::now();
    for (auto it : *gContactPoints)
    {
      pub->msg_contact_info->header.frame_id = gRoot;
      pub->msg_contact_info->depth = it.separation;
      pub->msg_contact_info->position = SimPxToROSMsg<geometry_msgs::Point>(it.position);
      pub->msg_contact_info->normal = SimPxToROSMsg<geometry_msgs::Vector3>(it.normal);
      pub->contact_info.publish(*pub->msg_contact_info);
    }
#endif

    rSimulationData.data[0] = gTimes->ik;
    rSimulationData.data[1] = gTimes->step_prep;
    rSimulationData.data[2] = gTimes->step;
    rSimulationData.data[3] = gTimes->px;
    rSimulationData.data[4] = gTimes->ocp;
    rSimulationData.data[5] = gTimes->actors;
    rSimulationData.data[6] = gTimes->fk;
    rSimulationData.data[7] = gTimes->total;

    pub->simulation_data.publish(rSimulationData);
    
  }

  void SimROSVisualizationTimerCallback(const ros::TimerEvent& event, ros::Publisher& pub)
  {
    int i = 0;
    visualization_msgs::MarkerArray markers;
    for (auto it : *gThrowsTransforms)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::Point>(it.p);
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
      i++;
    }
#if ENABLE_CONTACT_REPORT
    i = PX_MAX_U8;
    for(auto it : *gContacts)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "contacts";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::Point>(it);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      i++;
    }
#if SHOW_MILD_CONTACTS
    i = 2*PX_MAX_U8;
    for(auto it : *gMildContacts)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "mild_contacts";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::Point>(it);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.g = 1.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      i++;
    }
#endif
#endif
    i = 4*PX_MAX_U8;
    for(auto it : *gObstaclesTransforms)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::Point>(it.second.p);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.2f;
      marker.scale.y = 0.2f;
      marker.scale.z = 0.2f;
      marker.color.a = 0.8f;
      marker.color.r = 0.f;
      marker.color.g = 1.f;
      marker.color.b = 0.f;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
      i++;
    }
    i = 5*PX_MAX_U8;
    for (auto it : *gMeshActorsData)
    {
      visualization_msgs::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = ros::Time::now();
      marker.id = i;
      marker.ns = "mesh_actors";
      marker.type = visualization_msgs::Marker::MESH_RESOURCE;
      marker.action = visualization_msgs::Marker::MODIFY;
      marker.pose = SimPxToROSMsg<geometry_msgs::Pose>(it.second.origin);
      marker.scale = SimPxToROSMsg<geometry_msgs::Vector3>(it.second.scale);
      marker.color.a = 1.f;
      marker.color.r = 1.f;
      marker.mesh_resource = it.second.mesh_resource;
      marker.lifetime = ros::Duration(1.0f);
      markers.markers.push_back(marker);
    }
    pub.publish(markers);
  }

#if TF_SUBGROUPS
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
#endif

  struct SimROSDynamicReconfigure
  {
    SimROSDynamicReconfigure(ros::NodeHandle& nh)
    {
      dynamic_reconfigure::Server<sim::SimControlConfig>::CallbackType f1;
      f1 = boost::bind(&sim::SimROSConfigCallback, _1, _2);
      control_server = new dynamic_reconfigure::Server<sim::SimControlConfig>(ros::NodeHandle(nh, "sim_control"));
      control_server->setCallback(f1);
      
      dynamic_reconfigure::Server<sim::SimGraspConfig>::CallbackType f2;
      f2 = boost::bind(&sim::SimROSGraspConfigCallback, _1, _2);
      grasp_server = new dynamic_reconfigure::Server<sim::SimGraspConfig>(ros::NodeHandle(nh, "sim_grasp"));
      grasp_server->setCallback(f2);

      dynamic_reconfigure::Server<sim::SimThrowsConfig>::CallbackType f3;
      f3 = boost::bind(&sim::SimROSThrowsConfigCallback, _1, _2);
      throws_server = new dynamic_reconfigure::Server<sim::SimThrowsConfig>(ros::NodeHandle(nh, "sim_throws"));
      throws_server->setCallback(f3);
    }
      dynamic_reconfigure::Server<sim::SimControlConfig>* control_server;
      dynamic_reconfigure::Server<sim::SimGraspConfig>* grasp_server;
      dynamic_reconfigure::Server<sim::SimThrowsConfig>* throws_server;
  };

#if DYNAMIC_CONTACT_THRESHOLD
  void SimROSDynamicContactThresholdCallback(const std_msgs::Float64::ConstPtr& msg)
  {
    gDynamicContactThreshold = msg->data;
  };
#endif

  struct SimROSSubscribers
  {
    SimROSSubscribers(ros::NodeHandle& nh)
    {
      pose = nh.subscribe<geometry_msgs::TransformStamped>("target_pose", 10, sim::SimROSPoseCallback);
      twist = nh.subscribe<geometry_msgs::TwistStamped>("target_twist", 10, sim::SimROSTwistCallback);
      throws = nh.subscribe<geometry_msgs::PoseStamped>("throws", 10, sim::SimROSRvizThrowCallback);
      obstacles = nh.subscribe<geometry_msgs::TransformStamped>("obstacles", 10, sim::SimROSObstacleCallback);
      state = nh.subscribe<sensor_msgs::JointState>("set_joint_states", 10, sim::SimROSSetJointStateCallback);
      mesh_actors = nh.subscribe<visualization_msgs::Marker>("mesh_actors", 10, sim::SimROSMeshActorsCallback);
      target_joint_states = nh.subscribe<sensor_msgs::JointState>("target_joint_states", 10, sim::SimROSJointStateCallback);
#if DYNAMIC_CONTACT_THRESHOLD
      dyn_contact_threshold = nh.subscribe<std_msgs::Float64>("contact_threshold", 10, sim::SimROSDynamicContactThresholdCallback);
#endif
    }
    ros::Subscriber pose;
    ros::Subscriber twist;
    ros::Subscriber throws;
    ros::Subscriber obstacles;
    ros::Subscriber state;
    ros::Subscriber mesh_actors;
    ros::Subscriber target_joint_states;
#if DYNAMIC_CONTACT_THRESHOLD
    ros::Subscriber dyn_contact_threshold;
#endif
  };

  struct SimROSTimers
  {
    SimROSTimers(ros::NodeHandle& nh, const SimROSPublishers* pub, float rate_hz = 30.f)
    {
      listener = new tf::TransformListener();
      update = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSTimerCallback, _1, pub));
      viz = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSVisualizationTimerCallback, _1, pub->scene_markers));
#if TF_SUBGROUPS
      tf = nh.createTimer(ros::Duration(1.f/rate_hz), boost::bind(sim::SimROSTfTimerCallback, _1, listener));
#endif
    }
    ros::Timer update;
    ros::Timer viz;
#if TF_SUBGROUPS
    ros::Timer tf;
#endif
    tf::TransformListener* listener;
  };

  struct SimROS
  {
    SimROS(ros::NodeHandle& nh, int loop_hz)
    {
      pub = new SimROSPublishers(nh);
      sub = new SimROSSubscribers(nh);
      timers = new SimROSTimers(nh, pub, loop_hz);
      reconfigure = new SimROSDynamicReconfigure(nh);
#if USE_POSE_DELTA
      reset_zero_pose_service = new ros::ServiceServer(nh.advertiseService("reset_zero_pose", &SimROS::reset_zero_pose, this));
#endif  
    }
    SimROSPublishers* pub;
    SimROSSubscribers* sub;
    SimROSTimers* timers;
    SimROSDynamicReconfigure* reconfigure;
#if USE_POSE_DELTA
    private:
      bool reset_zero_pose(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res)
      {
        for(auto it : gArticulationPtrBuffer)
        {
          it->reset_fixed_frame_transform();
        }
        res.success = true;
        return true;
      }
      ros::ServiceServer* reset_zero_pose_service;
#endif
  };

  static sim::SimROS* rSim;
  bool rSilent = false;

} // namespace sim

#endif // SIM_ROS_HPP
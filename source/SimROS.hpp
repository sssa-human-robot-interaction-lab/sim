#ifndef SIM_ROS_HPP
#define SIM_ROS_HPP

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <moveit_msgs/msg/cartesian_trajectory.hpp>
#include <moveit_msgs/msg/contact_information.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#if USE_POSE_DELTA
  #include <std_srvs/srv/trigger.hpp>
#endif

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "SimROSConversions.hpp"

namespace sim
{

  static std_msgs::msg::Bool rIsValid;
  static sensor_msgs::msg::JointState rJointState;
  static moveit_msgs::msg::CartesianTrajectory rPose;
  static std_msgs::msg::Float64MultiArray rSimulationData;

  struct SimROSPublishers
  {
    SimROSPublishers(rclcpp::Node::SharedPtr node)
    {
      is_valid = node->create_publisher<std_msgs::msg::Bool>("is_valid", 1);
      joint_states = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
      px_joint_states = node->create_publisher<sensor_msgs::msg::JointState>("px_joint_states", 1);
      raw_joint_states = node->create_publisher<sensor_msgs::msg::JointState>("raw_joint_states", 1);
      near_joint_states = node->create_publisher<sensor_msgs::msg::JointState>("near_joint_states", 1);
      simulation_data = node->create_publisher<std_msgs::msg::Float64MultiArray>("simulation_data", 1);
      scene_markers = node->create_publisher<visualization_msgs::msg::MarkerArray>("scene_markers", 1);
      pose = new rclcpp::Publisher<moveit_msgs::msg::CartesianTrajectory>::SharedPtr[gArticulationPtrBuffer.size()];
      for(int i = 0; i < gArticulationPtrBuffer.size(); i++)
      {
        std::string name = "frame/" + gArticulationPtrBuffer[i]->name;
        pose[i] = node->create_publisher<moveit_msgs::msg::CartesianTrajectory>(name, 1);
      }
#if COLLISION_INFO
      collision_info = node->create_publisher<std_msgs::msg::String>("collision_info", 1);
      msg_collision_info = new std_msgs::msg::String();
#endif
#if CONTACT_INFO
      contact_info = node->create_publisher<moveit_msgs::msg::ContactInformation>("contact_info", 1);
      msg_contact_info = new moveit_msgs::msg::ContactInformation();
#endif
      params = node->create_publisher<std_msgs::msg::String>("sim_params", 1);
    }

    void publish_params()
    {
      std::stringstream strstream;
      strstream << "loop_hz,substeps,horizon,contact_rest_offset\n" << gParams->loop_hz << "," << gParams->substeps << "," << gParams->horizon << "," << gParams->contact_rest_offset;
      std_msgs::msg::String msg;
      msg.data = strstream.str();
      params->publish(msg);
    }

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_valid;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr px_joint_states;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr raw_joint_states;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr near_joint_states;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr simulation_data;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_markers;
    rclcpp::Publisher<moveit_msgs::msg::CartesianTrajectory>::SharedPtr* pose;
#if COLLISION_INFO
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr collision_info;
    std_msgs::msg::String* msg_collision_info;
#endif
#if CONTACT_INFO
    rclcpp::Publisher<moveit_msgs::msg::ContactInformation>::SharedPtr contact_info;
    moveit_msgs::msg::ContactInformation* msg_contact_info;
#endif
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr params;
  };

  void SimROSJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    for(int i = 0; i < msg->name.size(); i++)
    {
      auto it = gJointPtrs->find(msg->name[i]);
      if(it != gJointPtrs->end())
      {
        if (it->second.type() == typeid(SimRevoluteJoint*))
        {
          if (boost::apply_visitor([&](auto&& jdata) {return jdata->get();}, it->second))
          {
            boost::apply_visitor([&](auto&& jdata) {jdata->target_position = msg->position[i];}, it->second);
          }
          else
          {
            RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSJointStateCallback: joint '%s' was user disabled", msg->name[i].c_str());
          }
        }
        else if (it->second.type() == typeid(SimJointData*))
        {
          RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSJointStateCallback: joint '%s' cannot be controlled with target joint angle", msg->name[i].c_str());
        }
      }
      else
      {
        RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSJointStateCallback: invalid joint '%s' (mimic or not found)", msg->name[i].c_str());
      }
    }
  }

  void SimROSPoseCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg)
  {
    auto it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->name == msg->child_frame_id && data->fixed_frame == msg->header.frame_id;});
    if(it == gArticulationPtrBuffer.end())
    {
      it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->fixed_frame == msg->header.frame_id;});
      if(it == gArticulationPtrBuffer.end())
      {
        RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSPoseCallback: invalid fixed frame '%s' for end-effector '%s'", msg->header.frame_id.c_str(), msg->child_frame_id.c_str());
        return;
      }
      RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSPoseCallback: invalid end-effector '%s'", msg->child_frame_id.c_str());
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

  void SimROSTwistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    auto it = std::find_if(gArticulationPtrBuffer.begin(), gArticulationPtrBuffer.end(), 
      [&](SimArticulationData* data){return data->name == msg->header.frame_id;});
    if(it == gArticulationPtrBuffer.end())
    {
      RCLCPP_ERROR_ONCE(rclcpp::get_logger("rclcpp"), "SimROSTwistCallback: invalid end-effector '%s'", msg->header.frame_id.c_str());
      return;
    }
    PxU8 id = std::distance(gArticulationPtrBuffer.begin(), it);
    gArticulationPtrBuffer[id]->target_twist->linear = SimROSMsgToPx(msg->twist.linear);
    gArticulationPtrBuffer[id]->target_twist->angular = SimROSMsgToPx(msg->twist.angular);
    gArticulationPtrBuffer[id]->twist_mode = SimEnabled::eON;
  }

  void SimROSSetJointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    for(int i = 0; i < msg->name.size(); i++)
    {
      auto it = gJointPtrs->find(msg->name[i]);
      if(it != gJointPtrs->end())
      {
        boost::apply_visitor([&](auto&& jdata) {if(jdata->get()) jdata->position_ptr = new PxReal(msg->position[i]);}, it->second);
      }
    }
  }

  void SimROSRvizThrowCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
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

    rclcpp::sleep_for(std::chrono::milliseconds(300));
  }

  void SimROSObstacleCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg)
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

  void SimROSMeshActorsCallback(const visualization_msgs::msg::Marker::SharedPtr msg)
  {

    if(msg->action == visualization_msgs::msg::Marker::DELETEALL)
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
      if(msg->action == visualization_msgs::msg::Marker::DELETE)
      {
        gMeshActorsRemove->push(msg->ns);
        return;
      }

      if(msg->action == visualization_msgs::msg::Marker::MODIFY || msg->action == visualization_msgs::msg::Marker::ADD)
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
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Unsupported mesh format: %s", filename.c_str());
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

  void SimROSTimerCallback(const SimROSPublishers* pub)
  {
    rIsValid.data = gContacts->size() == 0;

    pub->is_valid->publish(rIsValid);

    rJointState.header.stamp = rclcpp::Clock().now();
    
    for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      boost::apply_visitor([&](auto&& jdata) {rJointState.position[jdata->id] = jdata->position;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {rJointState.velocity[jdata->id] = jdata->velocity;}, it->second);
      boost::apply_visitor([&](auto&& jdata) {rJointState.effort[jdata->id] = jdata->px_action;}, it->second);
    }
    pub->joint_states->publish(rJointState);

    rJointState.effort.clear();
    rJointState.velocity.clear();
    for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      boost::apply_visitor([&](auto&& jdata) {rJointState.position[jdata->id] = jdata->raw_position;}, it->second);
    }
    pub->raw_joint_states->publish(rJointState);

    for(auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      boost::apply_visitor([&](auto&& jdata) {rJointState.position[jdata->id] = jdata->near_position;}, it->second);
    }
    pub->near_joint_states->publish(rJointState);

    for(auto it : gArticulationPtrBuffer)
    {
      rPose.points[0].point.pose = SimPxToROSMsg<geometry_msgs::msg::Pose>(*it->pose);
      rPose.points[0].point.velocity = SimPxToROSMsg<geometry_msgs::msg::Twist>(*it->twist);
      moveit_msgs::msg::CartesianTrajectory trajectory;
      rPose.header.stamp = rclcpp::Clock().now();
      rPose.header.frame_id = gRoot;
      rPose.tracked_frame = it->name;
      pub->pose[it->id]->publish(rPose);
    }

#if COLLISION_INFO
    for(int i = 0; i < gCollisionMatrix->info.size(); i++)
    {
      pub->msg_collision_info->data = gCollisionMatrix->info.front();
      pub->collision_info->publish(*pub->msg_collision_info);
      gCollisionMatrix->info.pop();
    }
#endif

#if CONTACT_INFO
    pub->msg_contact_info->header.stamp = rclcpp::Clock().now();
    for (auto it : *gContactPoints)
    {
      pub->msg_contact_info->header.frame_id = gRoot;
      pub->msg_contact_info->depth = it.separation;
      pub->msg_contact_info->position = SimPxToROSMsg<geometry_msgs::msg::Point>(it.position);
      pub->msg_contact_info->normal = SimPxToROSMsg<geometry_msgs::msg::Vector3>(it.normal);
      pub->contact_info->publish(*pub->msg_contact_info);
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

    pub->simulation_data->publish(rSimulationData);
    
  }

  void SimROSVisualizationTimerCallback(rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub)
  {
    int i = 0;
    visualization_msgs::msg::MarkerArray markers;
    for (auto it : *gThrowsTransforms)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = rclcpp::Clock().now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::msg::Point>(it.p);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.1f;
      marker.scale.y = 0.1f;
      marker.scale.z = 0.1f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.color.g = 1.f;
      marker.color.b = 1.f;
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(100));
      markers.markers.push_back(marker);
      i++;
    }
#if ENABLE_CONTACT_REPORT
    i = PX_MAX_U8;
    for(auto it : *gContacts)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = rclcpp::Clock().now();
      marker.id = i;
      marker.ns = "contacts";
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::msg::Point>(it);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.r = 1.f;
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(1000));
      markers.markers.push_back(marker);
      i++;
    }
#if SHOW_MILD_CONTACTS
    i = 2*PX_MAX_U8;
    for(auto it : *gMildContacts)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = rclcpp::Clock().now();
      marker.id = i;
      marker.ns = "mild_contacts";
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::msg::Point>(it);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.05f;
      marker.scale.y = 0.05f;
      marker.scale.z = 0.05f;
      marker.color.a = 0.8f;
      marker.color.g = 1.f;
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(1000));
      markers.markers.push_back(marker);
      i++;
    }
#endif
#endif
    i = 4*PX_MAX_U8;
    for(auto it : *gObstaclesTransforms)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = rclcpp::Clock().now();
      marker.id = i;
      marker.ns = "throws";
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::MODIFY;
      marker.pose.position = SimPxToROSMsg<geometry_msgs::msg::Point>(it.second.p);
      marker.pose.orientation.w = 1.f;
      marker.scale.x = 0.2f;
      marker.scale.y = 0.2f;
      marker.scale.z = 0.2f;
      marker.color.a = 0.8f;
      marker.color.r = 0.f;
      marker.color.g = 1.f;
      marker.color.b = 0.f;
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(1000));
      markers.markers.push_back(marker);
      i++;
    }
    i = 5*PX_MAX_U8;
    for (auto it : *gMeshActorsData)
    {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = gRoot;
      marker.header.stamp = rclcpp::Clock().now();
      marker.id = i;
      marker.ns = "mesh_actors";
      marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
      marker.action = visualization_msgs::msg::Marker::MODIFY;
      marker.pose = SimPxToROSMsg<geometry_msgs::msg::Pose>(it.second.origin);
      marker.scale = SimPxToROSMsg<geometry_msgs::msg::Vector3>(it.second.scale);
      marker.color.a = 1.f;
      marker.color.r = 1.f;
      marker.mesh_resource = it.second.mesh_resource;
      marker.lifetime = rclcpp::Duration(std::chrono::milliseconds(1000));
      markers.markers.push_back(marker);
    }
    pub->publish(markers);
  }

#if TF_SUBGROUPS
  void SimROSTfTimerCallback(tf2_ros::Buffer* buffer)
  {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "SimROSTfTimerCallback: updating subgroup transforms");
    for(std::map<std::string, SimLinkData>::iterator it = gSubgroupLinks->begin(); it != gSubgroupLinks->end(); ++it)
    {
      if(buffer->canTransform(it->second.parent, it->first, rclcpp::Time(0)))
      {
      geometry_msgs::msg::TransformStamped transform;
      transform = buffer->lookupTransform(it->second.parent, it->first, rclcpp::Time(0));
      it->second.transform.p.x = transform.transform.translation.x;
      it->second.transform.p.y = transform.transform.translation.y;
      it->second.transform.p.z = transform.transform.translation.z;
      it->second.transform.q.x = transform.transform.rotation.x;
      it->second.transform.q.y = transform.transform.rotation.y;
      it->second.transform.q.z = transform.transform.rotation.z;
      it->second.transform.q.w = transform.transform.rotation.w;
      }
    }
  }
#endif

  struct SimROSDynamicReconfigure
  {
    SimROSDynamicReconfigure(rclcpp::Node::SharedPtr node)
    {
      // Implement parameter services for dynamic reconfigure
      node->declare_parameter("sim_control.joint_scale", 1.0);
      node->declare_parameter("sim_control.scale_attachment", 1.0);
      node->declare_parameter("sim_control.gripper_damping", 1.0);
      node->declare_parameter("sim_control.gripper_compliance", 1.0);
      node->declare_parameter("sim_control.task_scale", 1.0);
      node->declare_parameter("sim_control.null_gain", 1.0);

      node->declare_parameter("sim_grasp.rotation", 1.0);
      node->declare_parameter("sim_grasp.lock_mesh_actors", false);
      node->declare_parameter("sim_grasp.grasp_friction", true);

      node->declare_parameter("sim_throws.num", 1.0);
      node->declare_parameter("sim_throws.separation", 1.0);
      node->declare_parameter("sim_throws.prec", 1.0);
      node->declare_parameter("sim_throws.speed", 1.0);

      control_server = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &parameters) {
          for (const auto &param : parameters) {
            if (param.get_name() == "sim_control.joint_scale") {
              gJointSpeedScale->reconfigure(param.as_double());
            } else if (param.get_name() == "sim_control.scale_attachment") {
              gGripperAttachmentScale->reconfigure(param.as_double());
            } else if (param.get_name() == "sim_control.gripper_damping") {
              gGripperDriveParams->reconfigure(std::make_pair(param.as_double(), gGripperDriveParams->get().second));
            } else if (param.get_name() == "sim_control.gripper_compliance") {
              gGripperDriveParams->reconfigure(std::make_pair(gGripperDriveParams->get().first, param.as_double()));
            } else if (param.get_name() == "sim_control.task_scale") {
              SimComputeGains(SimTask::eVELOCITY, gParams->horizon, &gCoefficients->gain, &gCoefficients->damping);
              gCoefficients->gain *= param.as_double();
            } else if (param.get_name() == "sim_control.null_gain") {
              gCoefficients->null_gain = param.as_double();
            } else if (param.get_name() == "sim_grasp.rotation") {
              gGraspCoefficients->rotation = param.as_double();
            } else if (param.get_name() == "sim_grasp.lock_mesh_actors") {
              gGraspCoefficients->lock = SimEnabled(param.as_bool());
            } else if (param.get_name() == "sim_grasp.grasp_friction") {
              gGraspMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, !param.as_bool());
            } else if (param.get_name() == "sim_throws.num") {
              gThrowsCoefficients->num = param.as_double();
            } else if (param.get_name() == "sim_throws.separation") {
              gThrowsCoefficients->separation = param.as_double();
            } else if (param.get_name() == "sim_throws.prec") {
              gThrowsCoefficients->prec = param.as_double();
            } else if (param.get_name() == "sim_throws.speed") {
              gThrowsCoefficients->speed = param.as_double();
            }
          }
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          result.reason = "success";
          return result;
        });
    }
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr control_server;
  };

#if DYNAMIC_CONTACT_THRESHOLD
  void SimROSDynamicContactThresholdCallback(const std_msgs::msg::Float64::SharedPtr msg)
  {
    gDynamicContactThreshold = msg->data;
  };
#endif

  struct SimROSSubscribers
  {
    SimROSSubscribers(rclcpp::Node::SharedPtr node)
    {
      pose = node->create_subscription<geometry_msgs::msg::TransformStamped>("target_pose", 10, sim::SimROSPoseCallback);
      twist = node->create_subscription<geometry_msgs::msg::TwistStamped>("target_twist", 10, sim::SimROSTwistCallback);
      throws = node->create_subscription<geometry_msgs::msg::PoseStamped>("throws", 10, sim::SimROSRvizThrowCallback);
      obstacles = node->create_subscription<geometry_msgs::msg::TransformStamped>("obstacles", 10, sim::SimROSObstacleCallback);
      state = node->create_subscription<sensor_msgs::msg::JointState>("set_joint_states", 10, sim::SimROSSetJointStateCallback);
      mesh_actors = node->create_subscription<visualization_msgs::msg::Marker>("mesh_actors", 10, sim::SimROSMeshActorsCallback);
      target_joint_states = node->create_subscription<sensor_msgs::msg::JointState>("target_joint_states", 10, sim::SimROSJointStateCallback);
#if DYNAMIC_CONTACT_THRESHOLD
      dyn_contact_threshold = node->create_subscription<std_msgs::msg::Float64>("contact_threshold", 10, sim::SimROSDynamicContactThresholdCallback);
#endif
    }
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr pose;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr throws;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr obstacles;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state;
    rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr mesh_actors;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr target_joint_states;
#if DYNAMIC_CONTACT_THRESHOLD
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr dyn_contact_threshold;
#endif
  };

  struct SimROSTimers
  {
    SimROSTimers(rclcpp::Node::SharedPtr node, const SimROSPublishers* pub, float rate_hz = 30.f):
      pub(pub)
    {
      buffer = new tf2_ros::Buffer(node->get_clock());
      listener = new tf2_ros::TransformListener(*buffer);
      update = node->create_timer(std::chrono::duration<float>(1.f/rate_hz), std::bind(&sim::SimROSTimers::update_, this));
      viz = node->create_timer(std::chrono::duration<float>(1.f/rate_hz), std::bind(&sim::SimROSTimers::viz_, this));
#if TF_SUBGROUPS
      tf = node->create_timer(std::chrono::duration<float>(1.f/rate_hz), std::bind(&sim::SimROSTimers::tf_, this));
#endif
    }

    void update_()
    {
      sim::SimROSTimerCallback(pub);
    }

    void viz_()
    {
      sim::SimROSVisualizationTimerCallback(pub->scene_markers);
    }
#if TF_SUBGROUPS
    void tf_()
    {
      sim::SimROSTfTimerCallback(buffer);
    }
#endif

    rclcpp::TimerBase::SharedPtr update;
    rclcpp::TimerBase::SharedPtr viz;
#if TF_SUBGROUPS
    rclcpp::TimerBase::SharedPtr tf;
#endif

    tf2_ros::Buffer* buffer;
    tf2_ros::TransformListener* listener;

    const SimROSPublishers* pub;
  };

  struct SimROS
  {
    SimROS(rclcpp::Node::SharedPtr node, int loop_hz)
    {
      pub = new SimROSPublishers(node);
      sub = new SimROSSubscribers(node);
      timers = new SimROSTimers(node, pub, loop_hz);
      reconfigure = new SimROSDynamicReconfigure(node);
#if USE_POSE_DELTA
      reset_zero_pose_service = node->create_service<std_srvs::srv::Trigger>("reset_zero_pose", std::bind(&SimROS::reset_zero_pose, this, std::placeholders::_1, std::placeholders::_2));
#endif  
    }
    SimROSPublishers* pub;
    SimROSSubscribers* sub;
    SimROSTimers* timers;
    SimROSDynamicReconfigure* reconfigure;
#if USE_POSE_DELTA
    private:
      bool reset_zero_pose(const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res)
      {
        for(auto it : gArticulationPtrBuffer)
        {
          it->reset_fixed_frame_transform();
        }
        res->success = true;
        return true;
      }
      rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_zero_pose_service;
#endif
  };

  static sim::SimROS* rSim;
  bool rSilent = false;

} // namespace sim

#endif // SIM_ROS_HPP
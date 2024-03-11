#ifndef SIM_PARSE_URDF_HPP
#define SIM_PARSE_URDF_HPP

#include "SimMesh.hpp"
#include "SimParseSRDF.hpp"

namespace sim 

{
  std::vector<std::string> SimGetEndEffectors(std::string end_effector)
  {
    std::vector<std::string> end_effectors;
    std::istringstream iss(end_effector);
    std::string token;
    while(std::getline(iss, token, ' '))
    {
        end_effectors.push_back(token);
    }
    return end_effectors;
  }

  urdf::LinkConstSharedPtr SimGetParentCollisionChainLink(urdf::LinkConstSharedPtr link, std::vector<urdf::LinkConstSharedPtr>& chain_links)
  {
    auto it = std::find_if(chain_links.begin(), chain_links.end(), [&link](urdf::LinkConstSharedPtr l){return l->name == link->name;});
    if(it != chain_links.end() && it->get()->collision != nullptr)
      return link;
    else
      return SimGetParentCollisionChainLink(link->getParent(), chain_links);
  }
  
  template <class LinkMap>
  PxShape* SimCreateLinkPrimitiveShape(urdf::GeometrySharedPtr geom, std::string parent, std::map<std::string, LinkMap>& link_map, PxMaterial* material = gMaterial)
  {
      if (geom->type == urdf::Geometry::BOX)
      {
        urdf::Box* box = static_cast<urdf::Box*>(geom.get());
        return PxRigidActorExt::createExclusiveShape(*link_map[parent], PxBoxGeometry(box->dim.x/2.f, box->dim.y/2.f, box->dim.z/2.f), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      else if (geom->type == urdf::Geometry::CYLINDER)
      {
        urdf::Cylinder* cylinder = static_cast<urdf::Cylinder*>(geom.get());
        return PxRigidActorExt::createExclusiveShape(*link_map[parent], PxCapsuleGeometry(cylinder->radius, cylinder->length/2.f - cylinder->radius), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      else if (geom->type == urdf::Geometry::SPHERE)
      {
        urdf::Sphere* sphere = static_cast<urdf::Sphere*>(geom.get());
        return PxRigidActorExt::createExclusiveShape(*link_map[parent], PxSphereGeometry(sphere->radius), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      return nullptr;
  }

  void SimGetSubGroupLinks(urdf::LinkConstSharedPtr link, std::vector<urdf::LinkConstSharedPtr>* links)
  {
    for (unsigned int i = 0; i < link->child_links.size(); i++)
    {
      links->push_back(link->child_links[i]);
      SimGetSubGroupLinks(link->child_links[i], links);
    }
  }

  void SimInsertSubgroupLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, std::string parent)
  {
#ifdef GRIPPER_VISUAL
    if(link->visual != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->visual->geometry;
#else
    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
#endif
      PxShape* shape;
      PxTransform origin = PxTransform(PxIdentity);
      if (geom->type == urdf::Geometry::MESH)
      {
#ifndef CONVEX
        PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, link, 0.001f);
        shape = PxRigidActorExt::createExclusiveShape(*link_map[parent], PxTriangleMeshGeometry(pxmesh), *gGraspMaterial, PxShapeFlag::eSIMULATION_SHAPE);
#else
        PxConvexMesh* pxmesh = SimCreateConvexMesh(geom, link);
        shape = PxRigidActorExt::createExclusiveShape(*link_map[parent], PxConvexMeshGeometry(pxmesh), *gGraspMaterial, PxShapeFlag::eSIMULATION_SHAPE);
#endif
      }
      else 
      {
        shape = SimCreateLinkPrimitiveShape(geom, parent, link_map, gGraspMaterial);
#ifdef GRIPPER_VISUAL
        urdf::Pose pose = link->visual->origin;
#else
        urdf::Pose pose = link->collision->origin;
#endif
        origin.p = PxVec3(pose.position.x, pose.position.y, pose.position.z);
        origin.q = PxQuat(pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);
      }
      if(sMask.find(link->name) == sMask.end())
      {
        sMask[link->name] = sMask[parent];
      }
      shape->setRestOffset(CONTACT_REST_OFFSET);
      shape->setSimulationFilterData(PxFilterData(0,0,sMask[link->name],0));
      
      if (geom->type == urdf::Geometry::CYLINDER)
      {
        origin.q *= PxQuat(PxHalfPi, PxVec3(0, 1, 0));
      }

      if(gSubgroupLinks->find(link->name) == gSubgroupLinks->end())
        gSubgroupLinks->emplace(link->name, SimLinkData(link->name, parent, shape, origin));
      else
        gSubgroupLinks->at(link->name).link_shapes.push_back(SimLinkShape(shape, origin));
    }
  }

  void SimInsertSubgroupLink(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, std::vector<urdf::LinkConstSharedPtr>& chain_links)
  {

    std::string parent = SimGetParentCollisionChainLink(link, chain_links)->name;

#ifdef GRIPPER_VISUAL
    if(link->visual_array.size())
    {
      urdf::LinkSharedPtr link_ptr = std::make_shared<urdf::Link>(*link);
      for(urdf::VisualSharedPtr it : link->visual_array)
      {
        link_ptr->visual = it;
#else
    if(link->collision_array.size())
    {
      urdf::LinkSharedPtr link_ptr = std::make_shared<urdf::Link>(*link);
      for(urdf::CollisionSharedPtr it : link->collision_array)
      {
        link_ptr->collision = it;
#endif
        SimInsertSubgroupLinkShape(link_ptr, link_map, parent);
      }
    }
    else
    {
      SimInsertSubgroupLinkShape(link, link_map, parent);
    }

  }

  void SimGetChainLinks(std::vector<urdf::LinkConstSharedPtr>* chain_links, urdf::Model urdf, std::string root, std::string tip)
  {
    
    KDL::Tree tree;
    kdl_parser::treeFromUrdfModel(urdf, tree);

    KDL::Chain chain;
    tree.getChain(root, tip, chain);

    if(chain_links->size() == 0)
      chain_links->push_back(urdf.getLink(root));

    for (unsigned int i = 0; i < chain.getNrOfSegments(); i++)
    {
      if(std::find_if(chain_links->begin(), chain_links->end(), [&chain, &i](urdf::LinkConstSharedPtr l){return l->name == chain.getSegment(i).getName();}) == chain_links->end())
        chain_links->push_back(urdf.getLink(chain.getSegment(i).getName()));
    }

  }
 
  void SimInsertChainLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, bool fixed_frame = false)
  {
    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      if (geom->type == urdf::Geometry::MESH)
      {
        PxShape* shape = SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxConvexMesh>(geom, link, link_map); 
        shape->setRestOffset(CONTACT_REST_OFFSET);
        if(sMask.find(link->name) == sMask.end())
        {
          sMask[link->name] = PX_MAX_U8;
        }
        if(fixed_frame)
        {
          shape->setSimulationFilterData(PxFilterData(0,0,sMask[link->name],PX_MAX_U8));
        }
        else
        {
          shape->setSimulationFilterData(PxFilterData(0,0,sMask[link->name],0));
        }
      }
    }
  }

  void SimInsertChainLink(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, std::string fixed_frame)
  {

    if(link_map.find(link->name) != link_map.end())
        return;

    if(link_map.find(link->getParent()->name) == link_map.end())
      SimInsertChainLink(link->getParent(), link_map, fixed_frame);
      
    link_map[link->name] = gArticulation->createLink(link_map[link->getParent()->name], PxTransform(PxIdentity));

    link_map[link->name]->setName(link->name.c_str());

    SimInsertChainLinkShape(link, link_map, link->getParent()->name == fixed_frame);

    if(link->inertial != nullptr)
    {
      link_map[link->name]->setCMassLocalPose(PxTransform(
        PxVec3(link->inertial->origin.position.x,
        link->inertial->origin.position.y,
        link->inertial->origin.position.z),
        PxQuat(link->inertial->origin.rotation.x,
        link->inertial->origin.rotation.y,
        link->inertial->origin.rotation.z,
        link->inertial->origin.rotation.w)));
    }
    else
    {
        link_map[link->name]->setCMassLocalPose(PxTransform(PxIdentity));
    }
    link_map[link->name]->setMass(1e-3f);
    link_map[link->name]->setMassSpaceInertiaTensor(PxVec3(1e-3f));
    
    PxArticulationJointReducedCoordinate* joint = static_cast<PxArticulationJointReducedCoordinate*>(link_map[link->name]->getInboundJoint());

    joint->setParentPose(PxTransform(
      PxVec3(link->parent_joint->parent_to_joint_origin_transform.position.x,
      link->parent_joint->parent_to_joint_origin_transform.position.y,
      link->parent_joint->parent_to_joint_origin_transform.position.z),
      PxQuat(link->parent_joint->parent_to_joint_origin_transform.rotation.x,
      link->parent_joint->parent_to_joint_origin_transform.rotation.y,
      link->parent_joint->parent_to_joint_origin_transform.rotation.z,
      link->parent_joint->parent_to_joint_origin_transform.rotation.w)
    ));

    joint->setChildPose(PxTransform(PxIdentity));

    if(link->parent_joint->type == urdf::Joint::REVOLUTE)
    {
      joint->setJointType(PxArticulationJointType::eREVOLUTE_UNWRAPPED);
      joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eLIMITED);
      joint->setDrive(PxArticulationAxis::eSWING2, 0.f, 0.f, link->parent_joint->limits->effort, PxArticulationDriveType::eNONE);
      joint->setLimit(PxArticulationAxis::eSWING2, link->parent_joint->limits->lower, link->parent_joint->limits->upper);
      joint->setMaxJointVelocity(link->parent_joint->limits->velocity);

      gJointsData->emplace(link->parent_joint->name, SimJointData(gJointsData->size(), link->parent_joint->name));
      gJoints->emplace(link->parent_joint->name,link_map[link->name]->getInboundJoint());
    }
    else{
      joint->setJointType(PxArticulationJointType::eFIX);
    }

  }

  std::vector<urdf::LinkConstSharedPtr> SimGetOtherLinks(urdf::Model urdf, std::vector<urdf::LinkConstSharedPtr> chain_links, std::string fixed_frame)
  {
    std::vector<urdf::LinkConstSharedPtr> links;

    for (auto link : urdf.links_)
    {
      if(link.second->getParent() == nullptr)
        continue;
      if(std::find_if(chain_links.begin(), chain_links.end(), [&link](urdf::LinkConstSharedPtr l){return l->name == link.first;}) == chain_links.end())
      {
        if(std::find_if(chain_links.begin(), chain_links.end(), [&link](urdf::LinkConstSharedPtr l){return l->name == link.second->getParent()->name;}) != chain_links.end())
          continue;
        links.push_back(link.second);
      }
    }

    if(sMask.find(chain_links.front()->name) == sMask.end())
    {
      auto it = std::find_if(chain_links.front()->child_links.begin(), chain_links.front()->child_links.end(), [](urdf::LinkSharedPtr l){return sMask.find(l->name) != sMask.end();});
      if(it != chain_links.front()->child_links.end())
        sMask[chain_links.front()->name] = sMask[it->get()->name];
      else
        sMask[chain_links.front()->name] = PX_MAX_U16;
    }

    sMask[fixed_frame] = sMask[chain_links.front()->name];

    if(urdf.getLink(fixed_frame)->getParent() != nullptr)
      sMask[urdf.getLink(fixed_frame)->getParent()->name] = sMask[fixed_frame];

    return links;
  }  

  void SimInsertOtherLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map, std::string fixed_frame)
  {

    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      PxShape* shape;
      if (geom->type == urdf::Geometry::MESH)
      {
        shape = SimCreateLinkShape<std::map<std::string, PxRigidActor*>, PxTriangleMesh>(geom, link, link_map); 
      }
      else 
      {
        shape = SimCreateLinkPrimitiveShape(geom, link->name, link_map);
      }
      shape->setRestOffset(CONTACT_REST_OFFSET);
      if(sMask.find(link->name) == sMask.end())
      {
        sMask[link->name] = PX_MAX_U16;
      }
      if(std::find_if(link->child_links.begin(), link->child_links.end(), [&fixed_frame](urdf::LinkSharedPtr l){return l->name == fixed_frame;}) != link->child_links.end())
      {
        shape->setSimulationFilterData(PxFilterData(0,0,sMask[link->name],PX_MAX_U8));
      }
      else
      {
        shape->setSimulationFilterData(PxFilterData(0,0,sMask[link->name],0));
      }

      shape->setLocalPose(PxTransform(
        PxVec3(link->collision->origin.position.x,
        link->collision->origin.position.y,
        link->collision->origin.position.z),
        PxQuat(link->collision->origin.rotation.x,
        link->collision->origin.rotation.y,
        link->collision->origin.rotation.z,
        link->collision->origin.rotation.w)
      ));

    }
  }

  void SimInsertOtherLink(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map, std::string fixed_frame)
  {

    if(link_map.find(link->name) != link_map.end())
        return;

    if(link_map.find(link->getParent()->name) == link_map.end())
      SimInsertOtherLink(link->getParent(), link_map, fixed_frame);

    PxTransform parent_transform = link_map[link->getParent()->name]->getGlobalPose();

    PxTransform link_transform = parent_transform*PxTransform(
      PxVec3(link->parent_joint->parent_to_joint_origin_transform.position.x,
      link->parent_joint->parent_to_joint_origin_transform.position.y,
      link->parent_joint->parent_to_joint_origin_transform.position.z),
      PxQuat(link->parent_joint->parent_to_joint_origin_transform.rotation.x,
      link->parent_joint->parent_to_joint_origin_transform.rotation.y,
      link->parent_joint->parent_to_joint_origin_transform.rotation.z,
      link->parent_joint->parent_to_joint_origin_transform.rotation.w)
    );

    link_map[link->name] = gPhysics->createRigidStatic(link_transform);

    link_map[link->name]->setName(link->name.c_str());

    if (link->collision_array.size())
    {
      urdf::LinkSharedPtr link_ptr = std::make_shared<urdf::Link>(*link);
      for(urdf::CollisionSharedPtr it : link->collision_array)
      {
        link_ptr->collision = it;
        SimInsertOtherLinkShape(link_ptr, link_map, fixed_frame);
      }
    }
    else
    {
      SimInsertOtherLinkShape(link, link_map, fixed_frame);
    }    

    gScene->addActor(*link_map[link->name]);

  }

} // namespace sim

#endif // SIM_PARSE_URDF_HPP
#ifndef SIM_PARSE_URDF_HPP
#define SIM_PARSE_URDF_HPP

#include "SimMesh.hpp"
#include "SimROSMoveitCollisionMatrix.hpp"
#include "SimROSConversions.hpp"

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
        PxReal height = cylinder->length/2.f - cylinder->radius;
        return PxRigidActorExt::createExclusiveShape(*link_map[parent], PxCapsuleGeometry(cylinder->radius, PxClamp(height, 0.0f, PX_MAX_F32)), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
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

  template <class PxLink>
  void SimInsertSubgroupLinkShape(urdf::LinkConstSharedPtr link_ptr, std::map<std::string, PxLink*>& link_map, std::string parent, PxTransform joint = PxTransform(PxIdentity))
  {
    urdf::LinkSharedPtr link = std::make_shared<urdf::Link>(*link_ptr);
#if GRIPPER_VISUAL
    link->collision_array.clear();    
    if(link->visual != nullptr)
    {
      link->visual_array.push_back(link->visual);
    }
    for(auto visual : link->visual_array)
    {
      link->collision_array.push_back(urdf::CollisionSharedPtr(new urdf::Collision()));
      link->collision_array.back()->geometry = visual->geometry;
      link->collision_array.back()->origin = visual->origin;
    }
#else
    if(link->collision != nullptr)
    {
      link->collision_array.push_back(link->collision);
    }
#endif
    for (auto it : link->collision_array)
    {
      urdf::GeometrySharedPtr geom = it->geometry;
      urdf::Pose pose = it->origin;
      
      PxShape* shape;
      if (geom->type == urdf::Geometry::MESH)
      {
#if USE_CUDA && !GRIPPER_CONVEX
        PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, pose, HIGH_RES_SDF_SPACING);
        shape = PxRigidActorExt::createExclusiveShape(*link_map[parent], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
#else
        PxConvexMesh* pxmesh = SimCreateConvexMesh(geom, pose);
        shape = PxRigidActorExt::createExclusiveShape(*link_map[parent], PxConvexMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
#endif
      }
      else
      {
        shape = SimCreateLinkPrimitiveShape(geom, parent, link_map, gMaterial);
      }
      shape->setRestOffset(gParams->contact_rest_offset);
      shape->setContactOffset(gParams->contact_offset());
      gShapes.push_back(shape);
      assert(gCollisionMatrix->id.find(link->name) != gCollisionMatrix->id.end());
      shape->setSimulationFilterData(PxFilterData(SimActorType::eSUBGROUP,gCollisionMatrix->id[link->name],0,0));
      shape->setLocalPose(joint);

#if TF_SUBGROUPS
      PxTransform origin = SimROSMsgToPx(pose);
      if (geom->type == urdf::Geometry::CYLINDER)
      {
        origin.q *= PxQuat(PxHalfPi, PxVec3(0, 1, 0));
      }
      
      if(gSubgroupLinks->find(link->name) == gSubgroupLinks->end())
        gSubgroupLinks->emplace(link->name, SimLinkData(link->name, parent, shape, origin));
      else
        gSubgroupLinks->at(link->name).link_shapes.push_back(SimLinkShape(shape, origin));
#endif
    }
  }

  void SimInsertSubgroupLink(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, std::vector<urdf::LinkConstSharedPtr>& chain_links)
  {

    std::string parent = SimGetParentCollisionChainLink(link, chain_links)->name;

#if GRIPPER_VISUAL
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

  void SimInsertChainLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map)
  {
    std::vector<std::pair<urdf::GeometrySharedPtr, urdf::Pose>> collision_ptrs;
    if(link->collision_array.size())
    {
      for(urdf::CollisionSharedPtr it : link->collision_array)
      {
        collision_ptrs.push_back(std::make_pair(it->geometry, it->origin));
      }
    }
    else if(link->collision != nullptr)
    {
      collision_ptrs.push_back(std::make_pair(link->collision->geometry, link->collision->origin));
    }
    for (auto collision : collision_ptrs)
    {      
      PxShape* shape;
      PxTransform origin = PxTransform(PxIdentity);
      if (collision.first->type == urdf::Geometry::MESH)
      {
        shape = SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxConvexMesh>(collision.first, link, link_map);
      }
      else
      {
        shape = SimCreateLinkPrimitiveShape(collision.first, link->name, link_map);
        origin = SimROSMsgToPx(collision.second);
        if (collision.first->type == urdf::Geometry::CYLINDER)
        {
          origin.q *= PxQuat(PxHalfPi, PxVec3(0, 1, 0));
        }
      }

      shape->setRestOffset(gParams->contact_rest_offset);
      shape->setContactOffset(gParams->contact_offset());
      gShapes.push_back(shape);
      shape->setSimulationFilterData(PxFilterData(SimActorType::eMANIPULATOR,gCollisionMatrix->id[link->name],0,0));
      assert(gCollisionMatrix->id.find(link->name) != gCollisionMatrix->id.end());
      shape->setLocalPose(origin);

    }
  }

  void SimInsertChainLink(PxArticulationReducedCoordinate* articulation_ptr, urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map)
  {

    if(link_map.find(link->name) != link_map.end())
        return;

    if(link_map.find(link->getParent()->name) == link_map.end())
      SimInsertChainLink(articulation_ptr, link->getParent(), link_map);

    link_map[link->name] = articulation_ptr->createLink(link_map[link->getParent()->name], PxTransform(PxIdentity));
    link_map[link->name]->setName(link->name.c_str());

    SimInsertChainLinkShape(link, link_map);

    if(link->inertial != nullptr)
    {
        link_map[link->name]->setCMassLocalPose(SimROSMsgToPx(link->inertial->origin));
    }
    else
    {
        link_map[link->name]->setCMassLocalPose(PxTransform(PxIdentity));
    }
    // link_map[link->name]->setMass(1e-3f);
    // link_map[link->name]->setMassSpaceInertiaTensor(PxVec3(1e-3f));

    PxArticulationJointReducedCoordinate* joint = static_cast<PxArticulationJointReducedCoordinate*>(link_map[link->name]->getInboundJoint());

    joint->setParentPose(SimROSMsgToPx(link->parent_joint->parent_to_joint_origin_transform));

    joint->setChildPose(PxTransform(PxIdentity));

    if(link->parent_joint->type == urdf::Joint::REVOLUTE)
    {
      joint->setJointType(PxArticulationJointType::eREVOLUTE_UNWRAPPED);
      joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eLIMITED);
      joint->setDrive(PxArticulationAxis::eSWING2, 0.f, 0.f, link->parent_joint->limits->effort, PxArticulationDriveType::eNONE);
      joint->setLimit(PxArticulationAxis::eSWING2, link->parent_joint->limits->lower*SAFETY_POS_MARGIN, link->parent_joint->limits->upper*SAFETY_POS_MARGIN);
      joint->setMaxJointVelocity(link->parent_joint->limits->velocity);

      gJointsData->emplace(link->parent_joint->name, SimJointData(gJointsData->size(), link->parent_joint->name, link_map[link->name]->getInboundJoint()));
    }
#warning "TODO: prismatic joint support to be revisioned"
    else if(link->parent_joint->type == urdf::Joint::PRISMATIC)
    {
      joint->setJointType(PxArticulationJointType::ePRISMATIC);
      joint->setMotion(PxArticulationAxis::eZ, PxArticulationMotion::eLIMITED);
      joint->setDrive(PxArticulationAxis::eZ, 0.f, 0.f, link->parent_joint->limits->effort, PxArticulationDriveType::eNONE);
      joint->setLimit(PxArticulationAxis::eZ, link->parent_joint->limits->lower*SAFETY_POS_MARGIN, link->parent_joint->limits->upper*SAFETY_POS_MARGIN);
      joint->setMaxJointVelocity(link->parent_joint->limits->velocity);

      gJointsData->emplace(link->parent_joint->name, SimJointData(gJointsData->size(), link->parent_joint->name, link_map[link->name]->getInboundJoint()));
    }
    else{
      joint->setJointType(PxArticulationJointType::eFIX);
    }

  }

  std::vector<urdf::LinkConstSharedPtr> SimGetOtherLinks(urdf::Model urdf, std::vector<urdf::LinkConstSharedPtr> chain_links)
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

    return links;
  }

  void SimInsertOtherLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map)
  {
    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      PxShape* shape;
      PxTransform origin = PxTransform(PxIdentity);
      if (geom->type == urdf::Geometry::MESH)
      {
        shape = SimCreateLinkShape<std::map<std::string, PxRigidActor*>, PxTriangleMesh>(geom, link, link_map);
      }
      else
      {
        shape = SimCreateLinkPrimitiveShape(geom, link->name, link_map);
        origin = SimROSMsgToPx(link->collision->origin);
        if (geom->type == urdf::Geometry::CYLINDER)
        {
          origin.q *= PxQuat(PxHalfPi, PxVec3(0, 1, 0));
        }
      }
      shape->setRestOffset(gParams->contact_rest_offset);
      shape->setContactOffset(gParams->contact_offset());
      gShapes.push_back(shape);
      assert(gCollisionMatrix->id.find(link->name) != gCollisionMatrix->id.end());
      shape->setSimulationFilterData(PxFilterData(SimActorType::eOTHER,gCollisionMatrix->id[link->name],0,0));
      shape->setLocalPose(origin);
    }
  }

  void SimInsertOtherLink(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map)
  {

    if(link_map.find(link->name) != link_map.end())
        return;

    if(link_map.find(link->getParent()->name) == link_map.end())
      SimInsertOtherLink(link->getParent(), link_map);

    link_map[link->name] = gPhysics->createRigidStatic(link_map[link->getParent()->name]->getGlobalPose()*SimROSMsgToPx(link->parent_joint->parent_to_joint_origin_transform));
    link_map[link->name]->setName(link->name.c_str());

    if (link->collision_array.size())
    {
      urdf::LinkSharedPtr link_ptr = std::make_shared<urdf::Link>(*link);
      for(urdf::CollisionSharedPtr it : link->collision_array)
      {
        link_ptr->collision = it;
        SimInsertOtherLinkShape(link_ptr, link_map);
      }
    }
    else
    {
      SimInsertOtherLinkShape(link, link_map);
    }

    gStaticAggregate->addActor(*link_map[link->name]);

  }

} // namespace sim

#endif // SIM_PARSE_URDF_HPP
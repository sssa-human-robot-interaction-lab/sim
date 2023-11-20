#ifndef SIM_PARSE_URDF_HPP
#define SIM_PARSE_URDF_HPP

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>
#include <urdf_model/joint.h>
#include <ros/package.h>

#include <PxPhysicsAPI.h>

#include "SimParseVTK.hpp"
#include "SimParseSRDF.hpp"

namespace sim 

{

  std::vector<urdf::LinkConstSharedPtr> SimGetChainLinks(urdf::Model urdf, std::string root, std::string tip)
  {
    
    KDL::Tree tree;
    kdl_parser::treeFromUrdfModel(urdf, tree);

    KDL::Chain chain;
    tree.getChain(root, tip, chain);

    std::vector<urdf::LinkConstSharedPtr> links;

    links.push_back(urdf.getLink(root));

    for (unsigned int i = 0; i < chain.segments.size(); i++)
    {
      links.push_back(urdf.getLink(chain.segments[i].getName()));
    }

    return links;

  }
  
  PxTriangleMesh* SimParseMesh(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link)
  {
    urdf::Mesh* mesh = static_cast<urdf::Mesh*>(geom.get());
    std::string filename = mesh->filename;
    filename.erase(0, strlen("package://"));
    size_t pos = filename.find("/");
    std::string package = filename.substr(0, pos);
    filename.erase(0, pos);
    std::string package_path = ros::package::getPath(package);
    filename = package_path + filename;

    sim::SimSTL stl = sim::SimGetSTLData(filename.c_str());

    PxTransform collision = PxTransform(
      PxVec3(link->collision->origin.position.x,
      link->collision->origin.position.y,
      link->collision->origin.position.z),
      PxQuat(link->collision->origin.rotation.x,
      link->collision->origin.rotation.y,
      link->collision->origin.rotation.z,
      link->collision->origin.rotation.w)
    );

    physx::PxVec3* verts = reinterpret_cast<physx::PxVec3*>(&stl.vertices[0][0]);
    for (unsigned int i = 0; i < stl.num_vertices; i++)
    {
      verts[i] = collision.transform(verts[i]);
    }

    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = (int)stl.num_vertices;
    meshDesc.points.stride = sizeof(PxVec3);
    meshDesc.points.data = reinterpret_cast<const physx::PxVec3*>(&verts[0][0]);
    meshDesc.triangles.count = (int)stl.num_triangles;
    meshDesc.triangles.stride = 3*sizeof(int);
    meshDesc.triangles.data = &stl.triangles[0][0];

    PxSDFDesc sdfDesc;
    sdfDesc.spacing = 0.004f;
    sdfDesc.subgridSize = 6U;
    sdfDesc.bitsPerSubgridPixel = PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL;
    sdfDesc.numThreadsForSdfConstruction = 16;

    meshDesc.sdfDesc = &sdfDesc;

    return PxCreateTriangleMesh(gCooking->getParams(), meshDesc,gPhysics->getPhysicsInsertionCallback());
  }

  void SimInsertChainLinkShape(urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, bool fixed_frame = false)
  {
    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      if (geom->type == urdf::Geometry::MESH)
      {
        PxTriangleMesh* pxmesh = SimParseMesh(geom, link);
        PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
        shape->setContactOffset(0.2f);
        shape->setRestOffset(0.002f);  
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
      link_map[link->name]->setMass(link->inertial->mass);
      link_map[link->name]->setMassSpaceInertiaTensor(PxVec3(link->inertial->ixx, link->inertial->iyy, link->inertial->izz));
      link_map[link->name]->setCMassLocalPose(PxTransform(
        PxVec3(link->inertial->origin.position.x,
        link->inertial->origin.position.y,
        link->inertial->origin.position.z),
        PxQuat(link->inertial->origin.rotation.x,
        link->inertial->origin.rotation.y,
        link->inertial->origin.rotation.z,
        link->inertial->origin.rotation.w)));
    }
    else{
      ROS_WARN("No inertial data for link %s", link->name.c_str());
      link_map[link->name]->setMass(link_map[link->getParent()->name]->getMass());
      link_map[link->name]->setMassSpaceInertiaTensor(link_map[link->getParent()->name]->getMassSpaceInertiaTensor());
      link_map[link->name]->setCMassLocalPose(PxTransform(PxIdentity));
    }
    
    gJoint = static_cast<PxArticulationJointReducedCoordinate*>(link_map[link->name]->getInboundJoint());

    gJoint->setParentPose(PxTransform(
      PxVec3(link->parent_joint->parent_to_joint_origin_transform.position.x,
      link->parent_joint->parent_to_joint_origin_transform.position.y,
      link->parent_joint->parent_to_joint_origin_transform.position.z),
      PxQuat(link->parent_joint->parent_to_joint_origin_transform.rotation.x,
      link->parent_joint->parent_to_joint_origin_transform.rotation.y,
      link->parent_joint->parent_to_joint_origin_transform.rotation.z,
      link->parent_joint->parent_to_joint_origin_transform.rotation.w)
    ));

    gJoint->setChildPose(PxTransform(PxIdentity));

    if(link->parent_joint->type == urdf::Joint::REVOLUTE)
    {
      gJoint->setJointType(PxArticulationJointType::eREVOLUTE_UNWRAPPED);
      gJoint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eLIMITED);
      gJoint->setDrive(PxArticulationAxis::eSWING2, 0.0f, 10.f, link->parent_joint->limits->effort, PxArticulationDriveType::eFORCE);
      // gJoint->setFrictionCoefficient(link->parent_joint->dynamics->friction);
      gJoint->setLimit(PxArticulationAxis::eSWING2, link->parent_joint->limits->lower, link->parent_joint->limits->upper);
      gJoint->setMaxJointVelocity(link->parent_joint->limits->velocity);
      
      gMapId->emplace(link->parent_joint->name,gMapId->size());
      gMap->emplace(link->parent_joint->name,link_map[link->name]->getInboundJoint());
      gAngles->emplace(link->parent_joint->name,0.0f);
      gSpeed->emplace(link->parent_joint->name,0.0f);
    }
    else{
      gJoint->setJointType(PxArticulationJointType::eFIX);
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
      sMask[chain_links.front()->name] = sMask[std::find_if(chain_links.front()->child_links.begin(), chain_links.front()->child_links.end(), [](urdf::LinkSharedPtr l){return sMask.find(l->name) != sMask.end();})->get()->name];

    sMask[fixed_frame] = sMask[chain_links.front()->name];

    if(urdf.getLink(fixed_frame)->getParent() != nullptr)
      sMask[urdf.getLink(fixed_frame)->getParent()->name] = sMask[fixed_frame];

    return links;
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

    if(link->collision != nullptr)
    {
      PxShape* shape;
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      if (geom->type == urdf::Geometry::MESH)
      {
        PxTriangleMesh* pxmesh = SimParseMesh(geom, link);
        shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      else if (geom->type == urdf::Geometry::BOX)
      {
        urdf::Box* box = static_cast<urdf::Box*>(geom.get());
        shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxBoxGeometry(box->dim.x/2.f, box->dim.y/2.f, box->dim.z/2.f), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      else if (geom->type == urdf::Geometry::CYLINDER)
      {
        urdf::Cylinder* cylinder = static_cast<urdf::Cylinder*>(geom.get());
        shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxCapsuleGeometry(cylinder->radius, cylinder->length/2.f), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      else if (geom->type == urdf::Geometry::SPHERE)
      {
        urdf::Sphere* sphere = static_cast<urdf::Sphere*>(geom.get());
        shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxSphereGeometry(sphere->radius), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
      }
      shape->setContactOffset(0.2f);
      shape->setRestOffset(0.002f);  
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

    }

    gScene->addActor(*link_map[link->name]);

  }

} // namespace sim

#endif // SIM_PARSE_URDF_HPP
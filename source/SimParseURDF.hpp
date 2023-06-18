#ifndef SIM_PARSE_URDF_HPP
#define SIM_PARSE_URDF_HPP

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/jntarray.hpp>
#include <urdf/model.h>
#include <urdf_model/joint.h>
#include <ros/package.h>

#include <PxPhysicsAPI.h>

#include "SimParseVTK.hpp"

namespace sim 

{
  static void SimInsertLink(urdf::LinkSharedPtr link, std::map<std::string, PxArticulationLink*>& it)
  {
    if(it.find(link->name) != it.end())
        return;

    if(it.find(link->getParent()->name) == it.end())
      SimInsertLink(link->getParent(), it);
      
    it[link->name] = gArticulation->createLink(it[link->getParent()->name], PxTransform(PxIdentity));

    if(link->collision != nullptr)
    {
      urdf::GeometrySharedPtr geom = link->collision->geometry;
      if (geom->type == urdf::Geometry::MESH)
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
        sdfDesc.spacing = 0.05f;
        sdfDesc.subgridSize = 6U;
        sdfDesc.bitsPerSubgridPixel = PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL;
        sdfDesc.numThreadsForSdfConstruction = 16;

        meshDesc.sdfDesc = &sdfDesc;

        PxTriangleMesh* pxmesh = PxCreateTriangleMesh(gCooking->getParams(), meshDesc,
          gPhysics->getPhysicsInsertionCallback());

        PxShape* shape = PxRigidActorExt::createExclusiveShape(*it[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
        
        PxRigidBodyExt::updateMassAndInertia(*it[link->name], link->inertial->mass);

      }
    }
    
    gJoint = static_cast<PxArticulationJointReducedCoordinate*>(it[link->name]->getInboundJoint());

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
      gJoint->setJointType(PxArticulationJointType::eREVOLUTE);
      gJoint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eFREE);
      gJoint->setFrictionCoefficient(0.1f);
    }
    else{
      gJoint->setJointType(PxArticulationJointType::eFIX);
    }

  }

} // namespace sim

#endif // SIM_PARSE_URDF_HPP
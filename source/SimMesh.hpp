#ifndef SIM_MESH_HPP
#define SIM_MESH_HPP

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>
#include <urdf_model/joint.h>
#include <ros/package.h>

#include <PxPhysicsAPI.h>

#include "SimParseVTK.hpp"

namespace sim 

{
  

  PxVec3* SimParseMesh(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, sim::SimSTL* stl)
  {
    urdf::Mesh* mesh = static_cast<urdf::Mesh*>(geom.get());
    std::string filename = mesh->filename;
    filename.erase(0, strlen("package://"));
    size_t pos = filename.find("/");
    std::string package = filename.substr(0, pos);
    filename.erase(0, pos);
    std::string package_path = ros::package::getPath(package);
    filename = package_path + filename;

    *stl = sim::SimGetSTLData(filename.c_str());

    PxTransform collision = PxTransform(
      PxVec3(link->collision->origin.position.x,
      link->collision->origin.position.y,
      link->collision->origin.position.z),
      PxQuat(link->collision->origin.rotation.x,
      link->collision->origin.rotation.y,
      link->collision->origin.rotation.z,
      link->collision->origin.rotation.w)
    );

    PxVec3* verts = reinterpret_cast<PxVec3*>(&stl->vertices[0][0]);
    for (unsigned int i = 0; i < stl->num_vertices; i++)
    {
      verts[i] = collision.transform(verts[i]);
    }

    return verts;

  }

  PxTriangleMesh* SimCreateTriangleMesh(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link)
  {
    SimSTL* stl = new SimSTL;
    PxVec3* verts = SimParseMesh(geom, link, stl);

    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = (int)stl->num_vertices;
    meshDesc.points.stride = sizeof(PxVec3);
    meshDesc.points.data = reinterpret_cast<const PxVec3*>(&verts[0][0]);
    meshDesc.triangles.count = (int)stl->num_triangles;
    meshDesc.triangles.stride = 3*sizeof(int);
    meshDesc.triangles.data = &stl->triangles[0][0];

    PxSDFDesc sdfDesc;
    sdfDesc.spacing = 0.004f;
    sdfDesc.subgridSize = 6U;
    sdfDesc.bitsPerSubgridPixel = PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL;
    sdfDesc.numThreadsForSdfConstruction = 16;

    meshDesc.sdfDesc = &sdfDesc;

    return PxCreateTriangleMesh(gCooking->getParams(), meshDesc,gPhysics->getPhysicsInsertionCallback());
  }
  
  PxConvexMesh* SimCreateConvexMesh(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link)
  {
    SimSTL* stl = new SimSTL;
    PxVec3* verts = SimParseMesh(geom, link, stl);

    PxConvexMeshDesc convexDesc;
    convexDesc.points.count = (int)stl->num_vertices;
    convexDesc.points.stride = sizeof(PxVec3);
    convexDesc.points.data = reinterpret_cast<const PxVec3*>(&verts[0][0]);
    convexDesc.flags = PxConvexFlag::eCOMPUTE_CONVEX;

    return PxCreateConvexMesh(gCooking->getParams(), convexDesc, gPhysics->getPhysicsInsertionCallback());
  }

  template <class LinkMap, class MeshType>
  PxShape* SimCreateLinkShape(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, LinkMap& link_map)
  {
    return nullptr;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxRigidActor*>, PxTriangleMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map)
  {
    PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, link);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gRigidMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    return shape;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxTriangleMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map)
  {
    PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, link);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    return shape;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxConvexMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map)
  {
    PxConvexMesh* pxmesh = SimCreateConvexMesh(geom, link);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxConvexMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    return shape;
  }

} // namespace sim

#endif // SIM_MESH_HPP
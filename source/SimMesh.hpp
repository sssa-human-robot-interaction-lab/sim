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
  std::string SimGetMeshResource(std::string filename)
  {
    filename.erase(0, strlen("package://"));
    size_t pos = filename.find("/");
    std::string package = filename.substr(0, pos);
    filename.erase(0, pos);
    std::string package_path = ros::package::getPath(package);
    return package_path + filename;
  }

  void SimParseMesh(urdf::GeometrySharedPtr geom, urdf::Pose origin, SimTriangleMeshData* mesh_data)
  {
    urdf::Mesh* mesh = static_cast<urdf::Mesh*>(geom.get());
    std::string filename = SimGetMeshResource(mesh->filename);
    std::string extension = filename.substr(filename.find_last_of(".") + 1);
    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);

    if (extension == "dae")
    {
      SimGetColladaData(mesh_data, filename.c_str(), mesh->scale);
    }
    else if (extension == "stl")
    {
      SimGetSTLData(mesh_data, filename.c_str(), mesh->scale);
    }
    else
    {
      std::cout << "Unsupported mesh format: " << filename << std::endl;
    }

    PxTransform origin_ = PxTransform(
      PxVec3(origin.position.x, origin.position.y, origin.position.z),
      PxQuat(origin.rotation.x, origin.rotation.y, origin.rotation.z, origin.rotation.w)
    );

    PxVec3 vert;
    for (unsigned int i = 0; i < mesh_data->num_vertices; i++)
    {
      vert = origin_.transform(PxVec3(mesh_data->vertices[i][0], mesh_data->vertices[i][1], mesh_data->vertices[i][2]));
      mesh_data->vertices[i][0] = vert.x;
      mesh_data->vertices[i][1] = vert.y;
      mesh_data->vertices[i][2] = vert.z;
    }
  }

  template <class PxMeshTypeDescPtr>
  void SimCreateSDFDesc(PxMeshTypeDescPtr desc, PxReal spacing)
  {
    desc->sdfDesc = new PxSDFDesc();
    desc->sdfDesc->spacing = spacing;
    desc->sdfDesc->subgridSize = 6U;
    desc->sdfDesc->bitsPerSubgridPixel = PxSdfBitsPerSubgridPixel::e16_BIT_PER_PIXEL;
    desc->sdfDesc->numThreadsForSdfConstruction = PxThread::getNbPhysicalCores();
  }

  PxTriangleMeshDesc SimCreateTriangleMeshDesc(const SimTriangleMeshData* mesh_data)
  {

    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = (int)mesh_data->num_vertices;
    meshDesc.points.stride = sizeof(PxVec3);
    meshDesc.points.data = reinterpret_cast<const PxVec3*>(&mesh_data->vertices[0][0]);
    meshDesc.triangles.count = (int)mesh_data->num_triangles;
    meshDesc.triangles.stride = 3*sizeof(int);
    meshDesc.triangles.data = &mesh_data->triangles[0][0];

#if USE_CUDA
    SimCreateSDFDesc(&meshDesc, mesh_data->spacing);
#endif

    return meshDesc;
  }

  PxTriangleMesh* SimCreateTriangleMesh(urdf::GeometrySharedPtr geom, urdf::Pose origin, PxReal spacing)
  {
    SimTriangleMeshData mesh_data(spacing);
    SimParseMesh(geom, origin, &mesh_data);

    PxTriangleMeshDesc meshDesc = SimCreateTriangleMeshDesc(&mesh_data);

    assert(PxValidateTriangleMesh(gCooking->getParams(), meshDesc) == true);

    return PxCreateTriangleMesh(gCooking->getParams(), meshDesc, gPhysics->getPhysicsInsertionCallback());
  }
  
  PxConvexMesh* SimCreateConvexMesh(urdf::GeometrySharedPtr geom, urdf::Pose origin)
  {
    SimTriangleMeshData mesh_data;
    SimParseMesh(geom, origin, &mesh_data);

    PxConvexMeshDesc convexDesc;
    convexDesc.points.count = (int)mesh_data.num_vertices;
    convexDesc.points.stride = sizeof(PxVec3);
    convexDesc.points.data = reinterpret_cast<const PxVec3*>(&mesh_data.vertices[0][0]);
    convexDesc.flags = PxConvexFlag::eCOMPUTE_CONVEX | PxConvexFlag::eQUANTIZE_INPUT;

#if USE_CUDA
    convexDesc.flags |= PxConvexFlag::eGPU_COMPATIBLE;
#endif

    return PxCreateConvexMesh(gCooking->getParams(), convexDesc, gPhysics->getPhysicsInsertionCallback());
  }

  template <class LinkMap, class MeshType>
  PxShape* SimCreateLinkShape(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, LinkMap& link_map, bool visual = false)
  {
    return nullptr;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxRigidActor*>, PxTriangleMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*>& link_map, bool visual)
  {
    PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, visual ? link->visual->origin : link->collision->origin, SDF_SPACING);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    return shape;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxTriangleMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, bool visual)
  {
    PxTriangleMesh* pxmesh = SimCreateTriangleMesh(geom, visual ? link->visual->origin : link->collision->origin, SDF_SPACING);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxTriangleMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    PxRigidBodyExt::updateMassAndInertia(*link_map[link->name], pow(10,-MASS_MAGNITUDE));
    return shape;
  }

  template <>
  PxShape* SimCreateLinkShape<std::map<std::string, PxArticulationLink*>, PxConvexMesh>(urdf::GeometrySharedPtr geom, urdf::LinkConstSharedPtr link, std::map<std::string, PxArticulationLink*>& link_map, bool visual)
  {
    PxConvexMesh* pxmesh = SimCreateConvexMesh(geom, visual ? link->visual->origin : link->collision->origin);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*link_map[link->name], PxConvexMeshGeometry(pxmesh), *gMaterial, PxShapeFlag::eSIMULATION_SHAPE);
    PxRigidBodyExt::updateMassAndInertia(*link_map[link->name], pow(10,-MASS_MAGNITUDE));
    return shape;
  }

} // namespace sim

#endif // SIM_MESH_HPP
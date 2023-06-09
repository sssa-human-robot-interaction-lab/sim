#ifndef SIM_GEOMETRY_H
#define SIM_GEOMETRY_H

#include "PxPhysicsAPI.h"

#include "SimParser.hpp"

using namespace physx;

namespace sim
{

PxArray<PxVec3> SimGetParticlesRigid(float sampling_radius, const char* file_name)
{
  SimSTL stl = SimGetSTLData(file_name);  
  PxTriangleMeshPoissonSampler* sampler = PxCreateTriangleMeshSampler(stl.triangles, stl.num_triangles, stl.vertices, stl.num_vertices, sampling_radius);
  return sampler->getSamples();
};

} // namespace sim

#endif // SIM_GEOMETRY_H
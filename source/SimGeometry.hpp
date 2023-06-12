#ifndef SIM_GEOMETRY_H
#define SIM_GEOMETRY_H

#include "PxPhysicsAPI.h"
#include "extensions/PxParticleExt.h"

#include "SimParser.hpp"

using namespace physx;
using namespace ExtGpu;

namespace sim
{

PxArray<PxVec3> SimGetPoissonParticlesRigid(float sampling_radius, const char* file_name)
{
  SimSTL stl = SimGetSTLData(file_name);  
  PxTriangleMeshPoissonSampler* sampler = PxCreateTriangleMeshSampler(stl.triangles, stl.num_triangles, stl.vertices, stl.num_vertices, sampling_radius);
  sampler->addSamplesInBox(stl.bounds,PxQuat(PxIdentity),false);
  return sampler->getSamples();
};

PxArray<PxVec3> SimGetParticlesRigid(float sampling_radius, const char* file_name)
{
  SimSTL stl = SimSampleSTLData(file_name, sampling_radius);
  PxArray<PxVec3> particles(stl.num_vertices);
  for (int i = 0; i < stl.num_vertices; ++i)
  {
    particles[i] = stl.vertices[i];
  }
  return particles;
};

} // namespace sim

#endif // SIM_GEOMETRY_H
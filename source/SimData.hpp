#ifndef SIM_DATA_H
#define SIM_DATA_H

#include "PxPhysicsAPI.h"

using namespace physx;

namespace sim
{

struct SimSTL
{
  PxBounds3 bounds;
  PxU32* triangles;
  PxU32 num_triangles;
  PxVec3* vertices;
  PxU32 num_vertices;
};

} // namespace sim

#endif // SIM_DATA_H
#ifndef SIM_DATA_H
#define SIM_DATA_H

#include "PxPhysicsAPI.h"

using namespace physx;

namespace sim
{

struct SimSTL
{
  PxBounds3 bounds;
  unsigned int** triangles;
  PxU32 num_triangles;
  float** vertices;
  PxU32 num_vertices;
};


template <typename T>
T** Sim2DArray(unsigned nrows, unsigned ncols, const T& val = T())
{
   if (nrows == 0)
        throw std::invalid_argument("number of rows is 0");
   if (ncols == 0)
        throw std::invalid_argument("number of columns is 0");
   T** ptr = nullptr;
   T* pool = nullptr;

       ptr = new T*[nrows];
       pool = new T[nrows*ncols]{val}; 

       for (unsigned i = 0; i < nrows; ++i, pool += ncols )
           ptr[i] = pool;

    return ptr;
};

} // namespace sim

#endif // SIM_DATA_H
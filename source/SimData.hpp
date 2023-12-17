#ifndef SIM_DATA_H
#define SIM_DATA_H

#include "PxPhysicsAPI.h"

using namespace physx;

namespace sim
{
     struct SimLinkData
     {
          SimLinkData(std::string name, std::string parent, PxShape* shape):
               name(name),
               parent(parent),
               shape(shape)
          {
               transform = PxTransform(PxIdentity);
          };
          
          std::string name;
          std::string parent;
          PxTransform transform;
          PxShape* shape;
     };

     struct SimJointData
     {
          SimJointData(uint16_t id, std::string name):
               id(id),
               name(name)
          {};
          
          bool fixed = false;
          uint16_t id;
          std::string name;
          PxReal position;
          PxReal velocity;
          PxReal acceleration;
          PxReal effort;
     };

     struct SimTriangleMeshData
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

     enum SimInv
     {
          eSVF,
          eDAMPED,
          eEXP,
          eTAN
     };

     struct SimCoefficients
     {
          PxReal gain = 1.f;
          PxReal lambda = 30.f;
          PxReal rest = 10.f;
          PxReal dt = 0.01f;
          PxReal scale = 0.f;
          PxReal prec = 1.f;
          SimInv pinv = SimInv::eTAN;
     };

     struct SimOperationalSpace
     {
          SimOperationalSpace(PxU32 dofs)
          {
               qvec.resize(dofs);
               e.resize(6);
               jac.resize(6, dofs);
               jacinv.resize(dofs, 6);
               dp = PxVec3(0.f);
               dq = PxQuat(PxIdentity);
               axis = PxVec3(0.f);
               angle = 0.f;
               dr = PxVec3(0.f);
          }
          
          void update(PxReal gain)
          {
               e(0) = dp.x;
               e(1) = dp.y;
               e(2) = dp.z;
               e(3) = dr.x;
               e(4) = dr.y;
               e(5) = dr.z;
               e *= gain;
               qvec = jacinv * e;
          }
          
          Eigen::MatrixXf jac;
          Eigen::MatrixXf jacinv;
          PxVec3 dp;
          PxQuat dq;
          PxVec3 axis;
          PxReal angle;
          PxVec3 dr;
          Eigen::VectorXf e;
          Eigen::VectorXf qvec;
          Eigen::JacobiSVD<Eigen::MatrixXf> svd;
     };

} // namespace sim

#endif // SIM_DATA_H
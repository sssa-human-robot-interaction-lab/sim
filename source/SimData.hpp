#ifndef SIM_DATA_H
#define SIM_DATA_H

#include <chrono>

#include "PxPhysicsAPI.h"

using namespace physx;

namespace sim
{
     struct SimTimes
     {
          void time(std::function<void()> f, PxReal* total)
          {
               std::chrono::high_resolution_clock::time_point tic = std::chrono::high_resolution_clock::now();
               f();
               *total = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - tic).count() / 1000.f;
          }

          void tic()
          {
               tic_ = std::chrono::high_resolution_clock::now();
          }

          void toc()
          {
               toc_ = std::chrono::high_resolution_clock::now();
               total = std::chrono::duration_cast<std::chrono::microseconds>(toc_ - tic_).count() / 1000.f;
          }

          PxReal ik;
          PxReal step_prep;
          PxReal step;
          PxReal ocp;
          PxReal throws;
          PxReal fk;
          PxReal total;
          std::chrono::high_resolution_clock::time_point tic_;
          std::chrono::high_resolution_clock::time_point toc_;
     };
     
     struct SimLinkShape
     {
          SimLinkShape(PxShape* shape, PxTransform origin):
               shape(shape),
               origin(origin)
          {};
          
          PxShape* shape;
          PxTransform origin;
     };

     struct SimLinkData
     {
          SimLinkData(std::string name, std::string parent, PxShape* shape, PxTransform origin):
               name(name),
               parent(parent)
          {
               link_shapes.push_back(SimLinkShape(shape, origin));
               transform = PxTransform(PxIdentity);
          };
          
          std::string name;
          std::string parent;
          PxTransform transform;
          std::vector<SimLinkShape> link_shapes;
     };
     struct SimJointData
     {
          SimJointData(uint16_t id, std::string name):
               id(id),
               name(name)
          {};
          
          uint16_t id;
          std::string name;
          PxReal position = 0.f;
          PxReal velocity = 0.f;
          PxReal acceleration = 0.f;
          PxReal effort = 0.f;
          PxReal* position_ptr = nullptr;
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
          PxReal gain = 5.f;
          PxReal damp = 0.5f;
          PxReal clamp = 0.5f;
          PxReal lambda = 25.f;
          PxReal wrench_ff = 0.f;
          PxReal wrench_fb = 0.f;
          PxReal velocity_ff = 1.f;
          PxReal position_ff = 1.f;
          SimInv pinv = SimInv::eTAN;
     };

     struct SimThrowsCoefficients
     {
          PxU8 num = 1;
          PxReal separation = 0.1f;
          PxReal prec = 1.f;
          PxReal speed = 1.f;
          PxReal restitution = 1.f;
          PxReal damping = 1.f;
          PxReal offset = 0.1f;
     };

     struct SimOperationalSpace
     {
          SimOperationalSpace(PxU32 dofs)
          {
               qvec.resize(dofs);
               xddot.resize(6);
               jac.resize(6, dofs);
               jacinv.resize(dofs, 6);
               dp = PxVec3(0.f);
               dq = PxQuat(PxIdentity);
               axis = PxVec3(0.f);
               angle = 0.f;
               dr = PxVec3(0.f);
          }
          
          void update()
          {
               xddot(0) = dp.x;
               xddot(1) = dp.y;
               xddot(2) = dp.z;
               xddot(3) = dr.x;
               xddot(4) = dr.y;
               xddot(5) = dr.z;
               qvec = jacinv * xddot;
          }
          
          Eigen::MatrixXf jac;
          Eigen::MatrixXf jacinv;
          PxVec3 dp;
          PxQuat dq;
          PxVec3 axis;
          PxReal angle;
          PxVec3 dr;
          Eigen::VectorXf xddot;
          Eigen::VectorXf qvec;
          Eigen::JacobiSVD<Eigen::MatrixXf> svd;
     };

} // namespace sim

#endif // SIM_DATA_H
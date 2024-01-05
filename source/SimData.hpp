#ifndef SIM_DATA_H
#define SIM_DATA_H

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

          PxReal ik_prep;
          PxReal ik;
          PxReal step_prep;
          PxReal step;
          PxReal conclude;
          PxReal throws;
          PxReal total;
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

     struct SimJointProjectionBuffer
     {
          SimJointProjectionBuffer(std::string name):
               name(name)
          {};

          void projectPosition(PxReal dt)
          {
               expected_projected_position = unconstrained_position + unconstrained_velocity * dt;
          }

          void correctPosition(PxReal dt, PxReal position)
          {
               constrained_velocity = unconstrained_velocity * (position - unconstrained_position) / (expected_projected_position - unconstrained_position);
               if(!std::isfinite(constrained_velocity))
                    constrained_velocity = unconstrained_velocity;
               constrained_position += constrained_velocity * dt;
          }

          std::string name;
          PxReal unconstrained_position = 0.f;
          PxReal unconstrained_velocity = 0.f;
          PxReal expected_projected_position = 0.f;
          PxReal constrained_position = 0.f;
          PxReal constrained_velocity = 0.f;
     };

     struct SimJointData
     {
          SimJointData(uint16_t id, std::string name):
               id(id),
               name(name),
               projection(name)
          {};
          
          bool fixed = false;
          uint16_t id;
          std::string name;
          PxReal position = 0.f;
          PxReal velocity = 0.f;
          PxReal acceleration = 0.f;
          PxReal effort = 0.f;
          SimJointProjectionBuffer projection;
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
          PxReal proj = 10.f;
          PxReal dt = 0.01f;
          PxReal scale = 0.f;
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
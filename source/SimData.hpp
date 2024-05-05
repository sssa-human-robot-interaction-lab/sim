#ifndef SIM_DATA_H
#define SIM_DATA_H

#include <time.h>
#include <ctype.h>
#include <unistd.h>

#include <chrono>
#include <future>
#include <iostream>

#include <Eigen/Dense>

#include "PxPhysicsAPI.h"

#include "../source/acados_ocp/include/linear_mass_controller.hpp"

typedef LinearMassController SimOcp;

using namespace physx;

namespace sim
{
     struct SimTimes
     {
          template <typename T>
          T time(std::function<T()> f, PxReal* total)
          {
               std::chrono::high_resolution_clock::time_point tic = std::chrono::high_resolution_clock::now();
               f();
               *total = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - tic).count() / 1000.f;
               return T();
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
          PxReal px;
          PxReal ocp;
          PxReal actors;
          PxReal fk;
          PxReal total;
          std::chrono::high_resolution_clock::time_point tic_;
          std::chrono::high_resolution_clock::time_point toc_;
     };

     template<>
     void SimTimes::time<void>(std::function<void()> f, PxReal* total)
     {
          std::chrono::high_resolution_clock::time_point tic = std::chrono::high_resolution_clock::now();
          f();
          *total = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - tic).count() / 1000.f;
     }

     template <>
     bool SimTimes::time<bool>(std::function<bool()> f, PxReal* total)
     {
          std::chrono::high_resolution_clock::time_point tic = std::chrono::high_resolution_clock::now();
          bool status = f();
          *total = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - tic).count() / 1000.f;
          return status;
     }
     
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
          SimJointData(uint16_t id, std::string name, PxArticulationJointReducedCoordinate* joint):
               id(id),
               name(name),
               joint(joint)
          {
               speed_limit = joint->getMaxJointVelocity();
          };

          void init_ocp(PxReal Tf, PxReal N)
          {
               ocp = new LinearMassController(Tf, N);

               x_lo[0] = joint->getLimitParams(PxArticulationAxis::eSWING2).low;
               x_up[0] = joint->getLimitParams(PxArticulationAxis::eSWING2).high;
               x_lo[1] = -joint->getMaxJointVelocity();
               x_up[1] = joint->getMaxJointVelocity();
               u_lo[0] = -joint->getDriveParams(PxArticulationAxis::eSWING2).maxForce;
               u_up[0] = joint->getDriveParams(PxArticulationAxis::eSWING2).maxForce;

               ocp->set_state_bounds(x_lo, x_up);
               ocp->set_control_bounds(u_lo, u_up);
          };

          PxReal compute_action(PxReal T, PxReal x0, PxReal v0, PxReal xf, PxReal vf) 
          {
               return (-2.f*(3.f*x0 - 3.f*xf + 2.f*T*v0 + T*vf))/(T*T);
          }

          bool solve_ocp(PxReal dt, PxReal ugain, bool match_velocities)
          {             
               px_position = joint->getJointPosition(PxArticulationAxis::eSWING2);
               if (match_velocities) px_velocity = joint->getJointVelocity(PxArticulationAxis::eSWING2);
               else px_velocity = 0.f;
               px_acceleration = compute_action(ocp->horizon(), position, velocity, px_position, px_velocity);
#if 1         
               ocp->x_init[0] =position;
               ocp->x_init[1] =velocity;
               ocp->u_init[0] =acceleration;
#if 1
               ocp->x_goal[0] = px_position;
               ocp->x_goal[1] = px_velocity;
               ocp->set_goal_state();
#else
#ifndef OCP_MARGIN
     #define OCP_MARGIN 0.01f
#endif
               if (px_position >= 0 && px_velocity >= 0){xe_lo[0] = px_position*(1.f - OCP_MARGIN); xe_up[0] = px_position;}
               else if (px_position >= 0 && px_velocity < 0){xe_lo[0] = px_position; xe_up[0] = px_position*(1.f + OCP_MARGIN);}
               else if (px_position < 0 && px_velocity >= 0){xe_lo[0] = px_position*(1.f + OCP_MARGIN); xe_up[0] = px_position;}
               else if (px_position < 0 && px_velocity < 0){xe_lo[0] = px_position; xe_up[0] = px_position*(1.f - OCP_MARGIN);}
               xe_lo[1] = px_velocity; xe_up[1] = px_velocity;
               ocp->set_goal_state(xe_lo, xe_up);
#endif              
               ocp->set_initial_state();
               
               if(!ocp->solve()) return false;
                              
               acceleration =ocp->u0[0];
               velocity += ugain*dt*acceleration;
#else
               velocity += ugain*dt*px_acceleration;
#endif
#if 0
#ifndef CLAMP_MARGIN
     #define CLAMP_MARGIN 0.3f
#endif
               if(px_velocity > CLAMP_MARGIN) velocity = PxClamp(velocity, 0.f, joint->getMaxJointVelocity());
               else if(px_velocity < -CLAMP_MARGIN) velocity = PxClamp(velocity, -joint->getMaxJointVelocity(), 0.f);
#endif
               position += dt*velocity;

               return true;
          };

          void solve_ocp_async(PxReal dt, PxReal ugain, bool match_velocities)
          {
               future = std::async(std::launch::async, &SimJointData::solve_ocp, this, dt, ugain, match_velocities);
          };

          bool solve_ocp_wait()
          {
               return future.get();
          };

          void update_state_bounds(PxReal speed_scale)
          {          
               joint->setMaxJointVelocity(speed_scale*speed_limit);
               x_lo[1] = -speed_scale*speed_limit;
               x_up[1] = speed_scale*speed_limit;
               ocp->set_state_bounds(x_lo, x_up);
          };
          
          uint16_t id;
          std::string name;

          std::future<bool> future;

          PxReal position = 0.f;
          PxReal velocity = 0.f;
          PxReal acceleration = 0.f;

          PxReal px_position = 0.f;
          PxReal px_velocity = 0.f;
          PxReal px_acceleration = 0.f;
          
          PxReal speed_limit = 0.f;

          PxReal* position_ptr = nullptr;

          PxArticulationJointReducedCoordinate* joint = nullptr;

          SimOcp* ocp;
          
          double xe_lo[NX] = {0.0};
          double xe_up[NX] = {0.0};
          double x_lo[NX] = {0.0};
          double x_up[NX] = {0.0};
          double u_lo[NU] = {0.0};
          double u_up[NU] = {0.0};
     };

     struct SimMeshActorData
     {
          SimMeshActorData(std::string mesh_resource, PxTransform origin, PxVec3 scale):
               mesh_resource(mesh_resource),
               origin(origin),
               scale(scale)
          {};
          std::string mesh_resource;
          PxTransform origin;
          PxVec3 scale;
     };

     struct SimTriangleMeshData
     {
          SimTriangleMeshData(PxReal spacing):
               spacing(spacing)
          {};
          
          PxBounds3 bounds;
          unsigned int** triangles;
          PxU32 num_triangles;
          float** vertices;
          PxU32 num_vertices;
          PxReal spacing;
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

     enum SimActorType
     {
          eOTHER,
          eMANIPULATOR,
          eSUBGROUP,
          eTHROW,
          eMESH
     };

     bool SimDoubleCheckCollisionType(unsigned int type1, unsigned int type2, unsigned int label1, unsigned int label2)
     {
          return (type1 == label1 && type2 == label2) || (type1 == label2 && type2 == label1);
     }

     bool SimCheckDisabledCollisionType(unsigned int t1, unsigned int t2)
     {
          if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eOTHER, SimActorType::eOTHER));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eOTHER, SimActorType::eTHROW));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eTHROW, SimActorType::eMESH));
          else return false;  

          return true;
     };

     bool SimCheckForcedCollisionType(unsigned int t1, unsigned int t2)
     {
          if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eSUBGROUP, SimActorType::eSUBGROUP));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eSUBGROUP, SimActorType::eTHROW));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eMANIPULATOR, SimActorType::eTHROW));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eSUBGROUP, SimActorType::eMESH));
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eMANIPULATOR, SimActorType::eMESH));
          else return false;

          return true; 
     };

     enum SimInv
     {
          eSVF,
          eDAMPED,
          eEXP,
          eTAN
     };

     enum SimTask
     {
          eVELOCITY,
          eACCELERATION
     };

     enum SimEnabled
     {
          eOFF,
          eON,
          eNONE
     };

     struct SimCoefficients
     {
          PxReal gain = 5.f;
          PxReal damping = 0.f;
          PxReal ugain = 1.f;
          PxReal lambda = 25.f;
          PxReal scale = 1.f;
          SimTask task = SimTask::eACCELERATION;
          SimInv pinv = SimInv::eTAN;
          bool match_vel = false;
     };

     struct SimGraspCoefficients
     {
          PxReal rotation = 1.f;
          SimEnabled lock = SimEnabled::eNONE;         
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

     struct SimTaskError
     {
          SimTaskError()
          {
               e.x = 0.f; e.y = 0.f; e.z = 0.f;
               e_dot.x = 0.f; e_dot.y = 0.f; e_dot.z = 0.f;
          }

          PxVec3 e;
          PxVec3 e_dot;
     };

     struct SimPositionError : SimTaskError
     {
          void update(PxVec3 position, PxVec3 target_position)
          {
               e = target_position - position;
          }

          void update(PxVec3 position, PxVec3 target_position, PxVec3 linear_twist)
          {
               update(position, target_position);
               e_dot = -linear_twist;
          }  
     };

     struct SimOrientationError : SimTaskError
     {
          void update(PxQuat quaternion, PxQuat target_quaternion)
          {
               q = quaternion.getConjugate()*target_quaternion;
               if(q.w < 0) q*=-1.f;
               q.toRadiansAndUnitAxis(angle, axis);
               e = quaternion.rotate(angle*axis);
          }

          void update(PxQuat quaternion, PxQuat target_quaternion, PxVec3 angular_twist)
          {
               update(quaternion, target_quaternion);
               e_dot = -angular_twist;
          }

          void scale(PxReal scale)
          {
               e *= scale;
               e_dot *= scale;
          }

          PxQuat q;
          PxReal angle;
          PxVec3 axis;
     };

     struct SimOperationalSpace
     {
          SimOperationalSpace(PxU32 dofs)
          {
               q_dot.resize(dofs);
               q_ddot.resize(dofs);
               e.resize(6);
               e_dot.resize(6);
               e_ddot.resize(6);
               jac.resize(6, dofs);
               jacinv.resize(dofs, 6);
          }

          void update()
          {
               e(0) = p.e.x; e(1) = p.e.y; e(2) = p.e.z; e(3) = o.e.x; e(4) = o.e.y; e(5) = o.e.z;
               e_dot(0) = p.e_dot.x; e_dot(1) = p.e_dot.y; e_dot(2) = p.e_dot.z; e_dot(3) = o.e_dot.x; e_dot(4) = o.e_dot.y; e_dot(5) = o.e_dot.z;
          }

          void update(float kp)
          {
               update();
               q_dot = jacinv * (kp * e);
          }

          void update(float kp, float kd)
          {
               update();
               q_ddot = jacinv * (kp * e + kd * e_dot);
          }

          Eigen::JacobiSVD<Eigen::MatrixXf> svd;

          Eigen::MatrixXf jac;
          Eigen::MatrixXf jacinv;

          SimPositionError p;
          SimOrientationError o;

          Eigen::VectorXf e;
          Eigen::VectorXf e_dot;
          Eigen::VectorXf e_ddot;

          Eigen::VectorXf q_dot;
          Eigen::VectorXf q_ddot;

     };

     struct SimCollisionMatrix
     {
          std::map<std::string, unsigned int> id;
          std::map<unsigned int, std::string> name;
          std::map<unsigned int, std::vector<unsigned int>> matrix;
          std::queue<std::string> info;
          std::stringstream strstream;

          bool is_disabled(std::string link1, std::string link2)
          {
               return std::find(matrix[id[link1]].begin(), matrix[id[link1]].end(), id[link2]) != matrix[id[link1]].end()
                    || std::find(matrix[id[link2]].begin(), matrix[id[link2]].end(), id[link1]) != matrix[id[link2]].end();
          }

          bool is_disabled(unsigned int id1, unsigned int id2)
          {
               return std::find(matrix[id1].begin(), matrix[id1].end(), id2) != matrix[id1].end()
                    || std::find(matrix[id2].begin(), matrix[id2].end(), id1) != matrix[id2].end();
          }

          void info_stream(unsigned int id, unsigned int t)
          {
               switch (t)
               {
                    case SimActorType::eTHROW:
                         strstream << "*throw*";
                         break;
                    case SimActorType::eMESH:
                         strstream << "*mesh*";
                         break;
                    default:
                         strstream << name[id];
                         break;
               }
               strstream << " (type ";
               switch (t)
               {
               case SimActorType::eMANIPULATOR:
                    strstream << "MANIPULATOR) ";
                    break;
               case SimActorType::eMESH:
                    strstream << "MESH) ";
                    break;
               case SimActorType::eOTHER:
                    strstream << "OTHER) ";
                    break;
               case SimActorType::eSUBGROUP:
                    strstream << "SUBGROUP) ";
                    break;
               case SimActorType::eTHROW:
                    strstream << "THROW) ";
                    break;
               default:
                    strstream << "UNKOWN " << t << ") ";
                    break;
               }
          }

          void init_stream(unsigned int id1, unsigned int id2, unsigned int t1, unsigned int t2)
          {
#if COLLISION_INFO
               strstream.str("");
               struct timespec ts;
               clock_gettime(CLOCK_REALTIME, &ts);
               strstream << "[SIM] [" << ts.tv_sec << "." << ts.tv_nsec;
               strstream << "] Pair: ";
               info_stream(id1, t1);
               strstream << "- ";
               info_stream(id2, t2); 
#endif              
          }

          void end_stream(const char* status)
          {
#if COLLISION_INFO
                    strstream << status;
                    if(info.size() > 10)
                    {
                         info.pop();
                    }
                    info.push(strstream.str());
#endif
          }
     };

     struct SimInitParams
     {
          int loop_hz = 100;
          int substeps = 5;
          PxReal horizon = 0.2f;
          PxReal contact_rest_offset = 0.004f;
     };

} // namespace sim

#endif // SIM_DATA_H
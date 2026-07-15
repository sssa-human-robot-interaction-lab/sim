// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_DATA_HPP
#define SIM_DATA_HPP

#include <time.h>
#include <ctype.h>
#include <unistd.h>

#include <chrono>
#include <future>
#include <iostream>

#include <Eigen/Dense>

#include <gsl/gsl_matrix.h>
#include <gsl/gsl_vector.h>
#include <gsl/gsl_blas.h>
#include <gsl/gsl_linalg.h>

#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>

#include <PxPhysicsAPI.h>

using namespace physx;

namespace sim
{
     struct SimUserJointLimits
     {
          SimUserJointLimits(std::string name):
               joint_name(name)
          {}

          void update(PxJointAngularLimitPair* pair)
          {
               if (lower) pair->lower = lower_limit;
               if (upper) pair->upper = upper_limit;
          }

          std::string info()
          {
               std::stringstream info_stream;
               switch ((lower ? 1 : 0) | (upper ? 2 : 0))
               {
               case 3: // both lower and upper are true
               info_stream << "User defined joint limits: [" << lower_limit << ", " << upper_limit << "] for joint " << joint_name;
               break;
               case 1: // only lower is true
               info_stream << "User defined lower joint limit " << lower_limit << " for joint " << joint_name;
               break;
               case 2: // only upper is true
               info_stream << "User defined upper joint limit " << upper_limit << " for joint " << joint_name;
               break;
               default:
               info_stream << "No limits defined for joint " << joint_name;
               break;
               }
               return info_stream.str();
          }

          std::string joint_name;
          bool lower = false;
          bool upper = false;
          double lower_limit = 0;
          double upper_limit = 0;
     };

     struct SimGripperLink
     {
          SimGripperLink(std::string name, PxRigidActor* link, PxTransform origin):
               name(name),
               link(link),
               origin(origin)
          {};
          std::string name;
          PxRigidActor* link;
          PxTransform origin;
     };

     struct SimGripperData
     {
          SimGripperData(PxArticulationReducedCoordinate* articulation, PxArticulationLink* parent, PxFixedJoint* attachment):
               articulation(articulation),
               parent(parent),
               attachment(attachment)
          {};
          void set_global_pose()
          {
               articulation->setRootGlobalPose(parent->getGlobalPose());
          }
          void scale_attachment(PxReal scale)
          {
               double dscale = static_cast<double>(scale);
               attachment->setInvMassScale0(exp(-dscale));
               attachment->setInvInertiaScale0(exp(-dscale));
               attachment->setInvInertiaScale1(exp(dscale));
               attachment->setInvMassScale1(exp(dscale));
          }
          PxArticulationLink* parent;
          PxArticulationReducedCoordinate* articulation;
          PxFixedJoint* attachment;
     };

     template <typename T>
     struct SimReconfigurable
     {
          SimReconfigurable(T data):
               data(data),
               new_data(data)
          {};
          void reconfigure(T new_data)
          {
               this->new_data = new_data;
          }
          void attach(std::function<void(T)> f)
          {
               this->f = f;
          }
          T get()
          {
               return data;
          }
          void update()
          {
               if (data != new_data)
               {
                    data = new_data;
                    f(data);
               }
          }
          private:
               T data;
               T new_data;
               std::function<void(T)> f;
     };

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
               scaled_speed_limit = speed_limit;

               PxArticulationLimit limit = joint->getLimitParams(PxArticulationAxis::eSWING2);
               lower_position_limit = limit.low;
               upper_position_limit = limit.high;
          };

         SimJointData(uint16_t id, std::string name, PxReal angle):
               id(id),
               name(name),
               position(angle)
          {}; 

          bool get()
          {
               return joint != nullptr;
          }

          void set_position(PxReal position)
          {
               this->position = position;
          }

          void set_target_position(PxReal target_position){
               throw std::runtime_error("SimJointData::set_target_position: not implemented for base class");
          };

          void set_velocity(PxReal velocity)
          {
               this->velocity = velocity;
          }

          PxReal compute_action(PxReal T, PxReal x0, PxReal v0, PxReal xf, PxReal vf) 
          {
               return (-2.f*(3.f*x0 - 3.f*xf + 2.f*T*v0 + T*vf))/(T*T);
          }

          PxReal compute_action(PxReal T, PxReal x0, PxReal v0, PxReal a0, PxReal xf, PxReal vf)
          {
               return -(3.f*(20.f*x0 - 20*xf + 12*T*v0 + 8*T*vf + 3*T*T*a0))/(T*T*T);
          }

          bool solve_ocp(PxReal horizon, PxReal dt, bool match_velocities)
          {             
               switch (joint->getJointType())
               {
                    case PxArticulationJointType::eREVOLUTE_UNWRAPPED:
                         px_position = joint->getJointPosition(PxArticulationAxis::eSWING2);
                         match_velocities ? px_velocity = joint->getJointVelocity(PxArticulationAxis::eSWING2) : px_velocity = 0.f;
                         break;
                    case PxArticulationJointType::ePRISMATIC:
                         px_position = joint->getJointPosition(PxArticulationAxis::eZ);
                         match_velocities ? px_velocity = joint->getJointVelocity(PxArticulationAxis::eZ) : px_velocity = 0.f;
                         break;
               }
#if JERK_OCP          
               px_action = compute_action(horizon, position, velocity, acceleration, px_position, px_velocity);
               acceleration = dt*px_action;
#else           
               px_action = compute_action(horizon, position, velocity, px_position, px_velocity);
               acceleration = px_action;
#endif               
               acceleration -= jac_inv_jac_dot_q_dot;
               

               velocity += dt*acceleration;
               position += dt*velocity;
               
               // velocity = last_velocity + 0.5f*dt*(last_acceleration + acceleration);
               // position += 0.5f*dt*(last_velocity + velocity);
               
               velocity = PxClamp(velocity, -scaled_speed_limit, scaled_speed_limit);
               position = PxClamp(position, -lower_position_limit, upper_position_limit);

               last_velocity = velocity;
               last_acceleration = acceleration;

               // return abs(velocity) < scaled_speed_limit;
               return true;
          };

          void update_state_bounds(PxReal speed_scale)
          {          
               scaled_speed_limit = speed_scale*speed_limit;
               joint->setMaxJointVelocity(scaled_speed_limit);
          };

          void clear()
          {
               velocity = 0.f;
               acceleration = 0.f;
               last_velocity = 0.f;
               last_acceleration = 0.f;
          }
          
          uint16_t id;
          std::string name;

          PxReal position = 0.f;
          PxReal velocity = 0.f;
          PxReal acceleration = 0.f;

          PxReal last_velocity = 0.f;
          PxReal last_acceleration = 0.f;

          PxReal px_position = 0.f;
          PxReal px_velocity = 0.f;
          PxReal px_action = 0.f;

          PxReal raw_position = 0.f;
          PxReal near_position = 0.f;
          PxReal target_position = 0.f;

          PxReal jac_inv_jac_dot_q_dot = 0.f;
          
          PxReal speed_limit = 0.f;
          PxReal scaled_speed_limit = 0.f;

          PxReal lower_position_limit = 0.f;
          PxReal upper_position_limit = 0.f;

          PxReal* position_ptr = nullptr;

          PxArticulationJointReducedCoordinate* joint = nullptr;
     };


     struct SimRevoluteJoint : public SimJointData
     {
          SimRevoluteJoint(std::string name, PxArticulationJointReducedCoordinate* joint, PxU16 id):
               SimJointData(id, name, joint)
          {
               drive = joint->getDriveParams(PxArticulationAxis::eSWING2);
          }
          SimRevoluteJoint(std::string name, PxReal angle, PxU16 id):
               SimJointData(id, name, angle)
          {
               joint = nullptr;
               position = angle;
          };
          void id_offset(PxU16 offset)
          {
               id += offset;
          }
          void set_drive_params(PxReal stiffness, PxReal armature)
          {
               
               double darmature = static_cast<double>(armature);
               
               if(joint != nullptr)
               {
                    double dstiffness = static_cast<double>(stiffness);
                    drive.stiffness = exp(-dstiffness);
                    drive.damping = exp(dstiffness);

                    joint->setDriveParams(PxArticulationAxis::eSWING2, drive);
                    joint->setArmature(PxArticulationAxis::eSWING2, exp(-darmature));
               }

               for(auto it : mimic)
               {
                    it->setArmature(PxArticulationAxis::eSWING2, exp(-darmature));
               }

          }

          void set_position(PxReal position)
          {
               this->position = position;
               if (joint != nullptr)
               {
                    joint->setJointPosition(PxArticulationAxis::eSWING2, position);
               }
               for (auto it : mimic)
               {
                    it->setJointPosition(PxArticulationAxis::eSWING2, position);
               }
          }

          void set_target_position(PxReal target_position)
          {
               if (target_position < lower_position_limit)
                    target_position = lower_position_limit;
               else if (target_position > upper_position_limit)
                    target_position = upper_position_limit;

               this->target_position = target_position;
          }

          void set_velocity(PxReal velocity)
          {
               this->velocity = velocity;
               if (joint != nullptr)
               {
                    joint->setJointVelocity(PxArticulationAxis::eSWING2, velocity);
               }
               for (auto it : mimic)
               {
                    it->setJointVelocity(PxArticulationAxis::eSWING2, velocity);
               }
          }

          PxArticulationDrive drive;
          std::vector<PxArticulationJointReducedCoordinate*> mimic;
     };

     struct SimKDLJacDotSolver
     {
          SimKDLJacDotSolver(KDL::Tree tree, std::string fixed_frame, std::string end_effector)
          {
               tree.getChain(fixed_frame, end_effector, chain);
               q_dot = KDL::JntArrayVel(chain.getNrOfJoints());
               jac_dot = KDL::Jacobian(chain.getNrOfJoints());
               jac_dot_solver = new KDL::ChainJntToJacDotSolver(chain);
          };

          void update()
          {
               jac_dot_solver->JntToJacDot(q_dot, jac_dot);
          }

          void update_q_dot(PxU8 id, PxReal position, PxReal velocity)
          {
               q_dot.q(id) = position;
               q_dot.qdot(id) = velocity;
          }

          KDL::Chain chain;
          KDL::JntArrayVel q_dot;
          KDL::Jacobian jac_dot;
          KDL::ChainJntToJacDotSolver* jac_dot_solver;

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

          SimTriangleMeshData(){};
          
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
          else if(SimDoubleCheckCollisionType(t1, t2, SimActorType::eTHROW, SimActorType::eTHROW));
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

     extern void SimComputeGains(SimTask task, float horizon, float* gain, float* damping);

     struct SimCoefficients
     {
          SimCoefficients(float horizon)
          {
               SimComputeGains(task, horizon, &gain, &damping);
          }

          PxReal gain = 1.f;
          PxReal damping = 0.f;
          PxReal scale = 1.f;

          PxReal null_gain = 1.f;

          SimTask task = SimTask::eVELOCITY;

          PxReal svf_nu = 10.f;
          PxReal svf_sigma_zero = 0.1f;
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

          void scale(PxReal scale)
          {
               e *= scale;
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

          PxQuat q;
          PxReal angle;
          PxVec3 axis;
     };

#if !USE_GSL
     struct SimOperationalSpace
     {
          SimOperationalSpace(PxU32 dofs):
               dofs(dofs)
          {
               q_dot_des.resize(dofs);
               q_ddot_des.resize(dofs);
               e.resize(6);
               e_dot.resize(6);
               e_ddot.resize(6);
               jac.resize(6, dofs);
               jacinv.resize(dofs, 6);
               sigmainv.resize(dofs, 6);
#if NULL_SPACE
               q.resize(dofs);
               q_dot.resize(dofs);
               sigma.resize(6, dofs);
               q_dot_null = Eigen::VectorXd::Zero(dofs);
               q_null = Eigen::VectorXd::Zero(dofs);
               eye = Eigen::MatrixXd::Identity(dofs, dofs);
          }
          void update_null(float kp, float kd = 0.f)
          {
               q_dot_null = (eye - (jacinv * jac))*(kp * (q_null - q) - kd * q_dot);
          }
#else
               q_dot_null = Eigen::VectorXd::Zero(dofs);
          }
#endif

          void update()
          {
               e(0) = p.e.x; e(1) = p.e.y; e(2) = p.e.z; e(3) = o.e.x; e(4) = o.e.y; e(5) = o.e.z;
               e_dot(0) = p.e_dot.x; e_dot(1) = p.e_dot.y; e_dot(2) = p.e_dot.z; e_dot(3) = o.e_dot.x; e_dot(4) = o.e_dot.y; e_dot(5) = o.e_dot.z;
          }

          void update(float kp)
          {
               update();
               q_dot_des = jacinv * (kp * e);
          }

          void update(float kp, float kd)
          {
               update();
               q_ddot_des = jacinv * (kp * e + kd * e_dot);
          }

          PxU8 dofs;

          Eigen::JacobiSVD<Eigen::MatrixXd> svd;

          Eigen::MatrixXd jac;
          Eigen::MatrixXd jacinv;          
          Eigen::MatrixXd sigmainv;

          Eigen::VectorXd q_dot_null;
#if NULL_SPACE
          Eigen::MatrixXd eye;
          Eigen::VectorXd q;
          Eigen::VectorXd q_dot;
          Eigen::VectorXd q_null;
          Eigen::MatrixXd sigma;
#endif

          SimPositionError p;
          SimOrientationError o;

          Eigen::VectorXd e;
          Eigen::VectorXd e_dot;
          Eigen::VectorXd e_ddot;

          Eigen::VectorXd q_dot_des;
          Eigen::VectorXd q_ddot_des;

     };
#else
     struct SimGSLOperationalSpace
     {
          SimGSLOperationalSpace(PxU32 dofs) : dofs(dofs)
          {
               q_dot_des = gsl_vector_alloc(dofs);
               q_ddot_des = gsl_vector_alloc(dofs);
               e = gsl_vector_alloc(6);
               e_dot = gsl_vector_alloc(6);
               e_ddot = gsl_vector_alloc(6);
               e_net = gsl_vector_alloc(6);
               jac = gsl_matrix_alloc(6, dofs);
               jacinv = gsl_matrix_alloc(dofs, 6);
               sigmainv = gsl_matrix_alloc(dofs, 6);
               gsl_matrix_set_zero(sigmainv);
#if NULL_SPACE
               q = gsl_vector_alloc(dofs);
               q_dot = gsl_vector_alloc(dofs);
               q_dot_null = gsl_vector_alloc(dofs);
               q_null = gsl_vector_alloc(dofs);
               gsl_vector_set_zero(q_null);
               temp_vec = gsl_vector_alloc(dofs);
               kp_term = gsl_vector_alloc(dofs);
               identity = gsl_matrix_alloc(dofs, dofs);
               jacinv_jac = gsl_matrix_alloc(dofs, dofs);
               sigma = gsl_matrix_alloc(6, dofs);
               gsl_matrix_set_zero(sigma);
#else
               q_dot_null = gsl_vector_alloc(dofs);
#endif
               Up = gsl_matrix_alloc(dofs, dofs);
               U = gsl_matrix_alloc(6, 6);
               V = gsl_matrix_alloc(dofs, dofs);
               S = gsl_vector_alloc(dofs);
               work = gsl_vector_alloc(dofs);
               temp_dofs_6 = gsl_matrix_alloc(dofs, 6);
               temp_6_dofs = gsl_matrix_alloc(6, dofs);
          }

          ~SimGSLOperationalSpace()
          {
               gsl_vector_free(q_dot_des);
               gsl_vector_free(q_ddot_des);
               gsl_vector_free(e);
               gsl_vector_free(e_dot);
               gsl_vector_free(e_ddot);
               gsl_vector_free(e_net);
               gsl_matrix_free(jac);
               gsl_matrix_free(jacinv);
               gsl_matrix_free(sigmainv);
          #if NULL_SPACE
               gsl_vector_free(q);
               gsl_vector_free(q_dot);
               gsl_vector_free(q_dot_null);
               gsl_vector_free(q_null);
               gsl_vector_free(temp_vec);
               gsl_vector_free(kp_term);
               gsl_matrix_free(identity);
               gsl_matrix_free(jacinv_jac);
          #else
               gsl_vector_free(q_dot_null);
          #endif
               gsl_matrix_free(Up);
               gsl_matrix_free(U);
               gsl_matrix_free(V);
               gsl_vector_free(S);
               gsl_vector_free(work);
               gsl_matrix_free(temp_dofs_6);
               gsl_matrix_free(temp_6_dofs);
          }

#if NULL_SPACE
          void update_null(float kp, float kd = 0.f)
          {
               gsl_matrix_set_identity(identity);
               gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.0, jacinv, jac, 0.0, jacinv_jac);
               gsl_matrix_sub(identity, jacinv_jac);

               gsl_vector_memcpy(temp_vec, q_null);
               gsl_vector_sub(temp_vec, q);

               gsl_vector_scale(temp_vec, kp);
               gsl_blas_dgemv(CblasNoTrans, 1.0, identity, temp_vec, 0.0, kp_term);

               gsl_vector_memcpy(temp_vec, q_dot);
               gsl_vector_scale(temp_vec, kd);
               gsl_vector_sub(kp_term, temp_vec);

               gsl_blas_dgemv(CblasNoTrans, 1.0, identity, kp_term, 0.0, q_dot_null);
          }
#else
          void update_null(float kp, float kd = 0.f)
          {
               gsl_vector_set_zero(q_dot_null);
          }
#endif

          void update()
          {
               gsl_vector_set(e, 0, p.e.x);
               gsl_vector_set(e, 1, p.e.y);
               gsl_vector_set(e, 2, p.e.z);
               gsl_vector_set(e, 3, o.e.x);
               gsl_vector_set(e, 4, o.e.y);
               gsl_vector_set(e, 5, o.e.z);

               gsl_vector_set(e_dot, 0, p.e_dot.x);
               gsl_vector_set(e_dot, 1, p.e_dot.y);
               gsl_vector_set(e_dot, 2, p.e_dot.z);
               gsl_vector_set(e_dot, 3, o.e_dot.x);
               gsl_vector_set(e_dot, 4, o.e_dot.y);
               gsl_vector_set(e_dot, 5, o.e_dot.z);
          }

          void update(float kp)
          {
               update();
               gsl_blas_dgemv(CblasNoTrans, kp, jacinv, e, 0.0, q_dot_des);
          }

          void update(float kp, float kd)
          {
               update();
               gsl_vector_memcpy(e_net, e_dot);
               gsl_vector_scale(e_net, kd);
               gsl_blas_daxpy(kp, e, e_net);
               gsl_blas_dgemv(CblasNoTrans, 1.0, jacinv, e_net, 0.0, q_ddot_des);
          }

          void update(const PxSpatialVelocity* twist)
          {
               gsl_vector_set(e_net, 0, twist->linear.x);
               gsl_vector_set(e_net, 1, twist->linear.y);
               gsl_vector_set(e_net, 2, twist->linear.z);
               gsl_vector_set(e_net, 3, twist->angular.x);
               gsl_vector_set(e_net, 4, twist->angular.y);
               gsl_vector_set(e_net, 5, twist->angular.z);
               gsl_blas_dgemv(CblasNoTrans, 1.0, jacinv, e_net, 0.0, q_dot_des);
          }

          PxU8 dofs;

          gsl_matrix* jac;
          gsl_matrix* jacinv;
          gsl_matrix* sigmainv;

          gsl_vector* q_dot_null;
#if NULL_SPACE
          gsl_vector* q;
          gsl_vector* q_dot;
          gsl_vector* q_null;
          gsl_vector* temp_vec;   
          gsl_vector* kp_term;    
          gsl_matrix* identity;   
          gsl_matrix* jacinv_jac; 
          gsl_matrix* sigma;
#endif

          SimPositionError p;
          SimOrientationError o;

          gsl_vector* e;
          gsl_vector* e_dot;
          gsl_vector* e_ddot;
          gsl_vector* e_net;

          gsl_vector* q_dot_des;
          gsl_vector* q_ddot_des;

          gsl_matrix* Up;
          gsl_matrix* U;
          gsl_matrix* V;
          gsl_vector* S;
          gsl_vector* work;
          gsl_matrix* temp_dofs_6;
          gsl_matrix* temp_6_dofs;

     };
#endif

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
          SimInitParams(PxReal loop_hz):
               loop_hz(loop_hz)
          {};

          PxReal contact_offset()
          {
               return PxClamp(0.02f,4.f*contact_rest_offset,PX_MAX_F32);
          }

          PxReal loop_hz;
#if OCP
          int substeps = 5;
          PxReal horizon = 0.2f;
#else
          int substeps = 1;
          PxReal horizon = 0.01f;
#endif
          PxReal contact_rest_offset = 0.0f;
     };

} // namespace sim

#endif // SIM_DATA_H
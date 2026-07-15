// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_PHYSICS_DATA_HPP
#define SIM_PHYSICS_DATA_HPP

#include <map>
#include <deque>
#include <queue>
#include <vector>
#include <future>

#include <boost/variant.hpp>
#include <boost/range/adaptor/filtered.hpp>

#include "SimMath.hpp"

#if OMNI_PVD
  #include "omnipvd/PxOmniPvd.h"
  #include "../pvdruntime/include/OmniPvdWriter.h"
  #include "../pvdruntime/include/OmniPvdFileWriteStream.h"
#endif

namespace sim
{
#if USE_CUDA
  static PxCudaContextManager* gCudaContextManager = NULL;
#endif
  static PxDefaultAllocator		gAllocator;
  static PxDefaultErrorCallback	gErrorCallback;
  static PxFoundation*			gFoundation		= NULL;
  static PxPvd*					gPvd			= NULL;
  static PxPvdTransport*			gTransport		= NULL;
  static PxPhysics*				gPhysics		= NULL;
  static PxCooking*				gCooking		= NULL;
  static PxDefaultCpuDispatcher*	gDispatcher		= NULL;
  static PxScene*					gScene			= NULL;
  static PxMaterial*				gMaterial		= NULL;

  static PxMaterial* gGraspMaterial	= NULL;
  static PxMaterial* gObstacleMaterial	= NULL;

  static PxTransform* gThrowPose = NULL;
  static PxTransform* gFixedFrameTransform = NULL;

  static PxReal gDt = 0.f;

  static PxReal gDynamicContactThreshold = -1.f;

  static PxAggregate* gStaticAggregate = NULL;
  static PxAggregate** gArticulationAggregates = NULL;

  static std::vector<PxShape*> gShapes;

  static std::map<std::string, std::pair<PxReal, PxReal>>* gJointLimits = NULL;
  static std::map<std::string, SimJointData>* gJointsData = NULL;
  static std::map<std::string, SimLinkData>* gSubgroupLinks = NULL;
  static std::map<std::string, SimRevoluteJoint>* gRevoluteJoints = NULL;
  static std::map<std::string, boost::variant<SimJointData*, SimRevoluteJoint*>>* gJointPtrs = NULL;

  static std::deque<PxRigidDynamic*>* gThrows = NULL;
  static std::deque<PxRigidStatic*>* gThrowsShadows = NULL;
  static std::deque<PxTransform>* gThrowsTransforms = NULL;
  static std::deque<PxRigidDynamic*>* gThrowsRemove = NULL;
  static std::queue<PxTransform>* gThrowsAdd = NULL;

  static std::map<std::string, PxRigidStatic*>* gObstacles = NULL;
  static std::map<std::string, PxTransform>* gObstaclesTransforms = NULL;
  static std::queue<std::string>* gObstaclesAdd = NULL;

#if DYNAMIC_ACTORS
  static std::map<std::string, PxRigidDynamic*>* gMeshActors = NULL;
#else
  static std::map<std::string, PxRigidStatic*>* gMeshActors = NULL;
#endif

  static std::map<std::string, SimMeshActorData>* gMeshActorsData = NULL;
  static std::queue<std::string>* gMeshActorsAdd = NULL;
  static std::queue<std::string>* gMeshActorsRemove = NULL;
  static std::queue<std::pair<std::string, PxTransform>>* gMeshActorsModify = NULL;

  static std::string gRoot;
  static std::string gInitStream;

  static std::vector<PxContactPairPoint>* gContactPoints = NULL;
  static std::deque<PxVec3>* gContacts = NULL;
  static std::deque<PxVec3>* gMildContacts = NULL;

  static SimCoefficients* gCoefficients = NULL;
  static SimGraspCoefficients* gGraspCoefficients = NULL;
  static SimThrowsCoefficients* gThrowsCoefficients = NULL;

  static SimTimes* gTimes = NULL;
  static SimCollisionMatrix* gCollisionMatrix = NULL;
  static SimInitParams* gParams = NULL;

  static SimReconfigurable<PxReal>* gJointSpeedScale = NULL;
  static SimReconfigurable<PxReal>* gGripperAttachmentScale = NULL;
  static SimReconfigurable<std::pair<PxReal, PxReal>>* gGripperDriveParams = NULL;

#if OMNI_PVD
  static PxOmniPvd* gOmniPvd = NULL;
  static std::string gOmniPvdPath;
#endif

  struct SimArticulationData
  {
    SimArticulationData(PxU8 id, PxArticulationReducedCoordinate* articulation, PxArticulationLink* effector, std::string fixed_frame, PxU8 scene_joints, SimGripperData* gripper = nullptr):
      id(id),
      fixed_frame(fixed_frame),
      articulation(articulation),
      effector(effector),
      gripper(gripper)
    {
      dofs = articulation->getDofs();
      joint_data_offset = scene_joints - dofs;

      name = effector->getName();

      cache = articulation->createCache();
      
      pose = new PxTransform(effector->getGlobalPose().p, effector->getGlobalPose().q);
      target_pose = new PxTransform(*pose);
      fixed_root_transform = new PxTransform(articulation->getRootGlobalPose());

      fixed_frame_transform = new PxTransform(PxIdentity);
      reset_fixed_frame_transform();
      
      twist = new PxSpatialVelocity();
      target_twist = new PxSpatialVelocity();
      target_twist->linear = PxVec3(0);
      target_twist->angular = PxVec3(0);

      wrench = new PxSpatialForce();
      wrench->force = PxVec3(0);
      wrench->torque = PxVec3(0);

#if USE_GSL
      op = new SimGSLOperationalSpace(dofs);
#else
      op = new SimOperationalSpace(dofs);
#endif

      articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION);
      articulation->computeDenseJacobian(*cache, jrows, jcols);
    };

    void reset_fixed_frame_transform()
    {
      fixed_frame_transform->p = effector->getGlobalPose().p;
      fixed_frame_transform->q = effector->getGlobalPose().q;
      fixed_frame_transform->p = fixed_frame_transform->p - fixed_root_transform->p;
      fixed_frame_transform->q = fixed_root_transform->q.getConjugate() * fixed_frame_transform->q;
    }

    void solve_ik()
    {
      articulation->computeDenseJacobian(*cache, jrows, jcols);

      for (PxU32 i = 0; i < 6; ++i)
      {
        for (PxU32 j = 0; j < jcols; ++j)
        {
#if USE_GSL
          gsl_matrix_set(op->jac,i,j,cache->denseJacobian[(jrows - 6 + i)*jcols + j]);
#else
          op->jac(i,j) = cache->denseJacobian[(jrows - 6 + i)*jcols + j];
#endif
        }
      }

      pose->p = effector->getGlobalPose().p;
      pose->q = effector->getGlobalPose().q;

      twist->linear = effector->getLinearVelocity();
      twist->angular = effector->getAngularVelocity();

      
      op->p.update(pose->p, target_pose->p, twist->linear);
      op->o.update(pose->q, target_pose->q, twist->angular);
      op->p.e = op->p.e.getNormalized() * PxClamp(op->p.e.magnitude(), 0.f, 1.f);
      op->p.scale(3.f*gParams->horizon/2.f);
      op->o.scale(gGraspCoefficients->rotation * 3.f*gParams->horizon/2.f);
  
#if USE_GSL
      SimGSLPseudoInverse(op, gCoefficients->svf_nu, gCoefficients->svf_sigma_zero);
#else
      SimPseudoInverse(op, gCoefficients->svf_nu, gCoefficients->svf_sigma_zero);
#endif

      PxU8 id;
#if NULL_SPACE
      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
#if USE_GSL
          gsl_vector_set(op->q, id, it->second.position);
          gsl_vector_set(op->q_dot, id, it->second.velocity);
#else
          op->q(id) = it->second.position;
          op->q_dot(id) = it->second.velocity;
#endif
        }
      }
      op->update_null(gCoefficients->null_gain,2.f*sqrt(gCoefficients->null_gain));
      update_dot_solver();
#endif
      if (twist_mode == SimEnabled::eON)
      {
        op->update(target_twist);
      }
      else
      {
        switch(gCoefficients->task)
        {
          case SimTask::eVELOCITY:
            op->update(gCoefficients->gain);
            break;
          case SimTask::eACCELERATION:
            op->update(gCoefficients->gain, gCoefficients->damping);
            break;
        }
      }

      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
          switch(gCoefficients->task)
          {
            case SimTask::eVELOCITY:
#if USE_GSL
              cache->jointVelocity[id] =  gsl_vector_get(op->q_dot_des, id) + gsl_vector_get(op->q_dot_null, id);
#else           
              cache->jointVelocity[id] =  op->q_dot_des(id) + op->q_dot_null(id);
#endif     
              break;
            case SimTask::eACCELERATION:
#if OCP
#if USE_GSL
              cache->jointVelocity[id] =  it->second.velocity + gParams->horizon*gsl_vector_get(op->q_ddot_des, id) + gsl_vector_get(op->q_dot_null, id);
#else
              cache->jointVelocity[id] =  it->second.velocity + gParams->horizon*op->q_ddot_des(id) + op->q_dot_null(id);
#endif
#else
#if USE_GSL
              cache->jointVelocity[id] =  it->second.velocity + gDt*gsl_vector_get(op->q_ddot_des, id) + gsl_vector_get(op->q_dot_null, id);
#else
              cache->jointVelocity[id] =  it->second.velocity + gDt*op->q_ddot_des(id) + op->q_dot_null(id);  
#endif
#endif
              break;
          }
          it->second.raw_position = it->second.position + cache->jointVelocity[id] * gDt;
          it->second.near_position = it->second.position + cache->jointVelocity[id] * gParams->horizon;
        }
      }
      articulation->applyCache(*cache, PxArticulationCacheFlag::eVELOCITY);
    }

    void solve_ik_async()
    {
      future = std::async(std::launch::async, &SimArticulationData::solve_ik, this);
    }

    void solve_ik_wait()
    {
      future.get();
    }

    void solve_fk()
    {
      bool update_pose = false;
      PxU8 id;
      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
          if (it->second.position_ptr != nullptr)
          {
#if NULL_SPACE
#if USE_GSL
            gsl_vector_set(op->q_null, id, it->second.position);
#else
            op->q_null(id) = it->second.position;
#endif
#endif
            it->second.position = *it->second.position_ptr;
            it->second.velocity = 0.0;
            it->second.position_ptr = nullptr;
            update_pose = true;
#if OCP
          }
          cache->jointPosition[it->second.id - joint_data_offset] = it->second.position;
          cache->jointVelocity[it->second.id - joint_data_offset] = it->second.velocity;
        }
      }
      articulation->applyCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
#else
            it->second.joint->setJointPosition(PxArticulationAxis::eSWING2,it->second.position);
            it->second.joint->setJointVelocity(PxArticulationAxis::eSWING2,0.0);
          }
          else 
            it->second.velocity = it->second.joint->getJointVelocity(PxArticulationAxis::eSWING2);
            it->second.position = it->second.joint->getJointPosition(PxArticulationAxis::eSWING2);
        }
      }
      if(update_pose) articulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION | PxArticulationKinematicFlag::eVELOCITY);
      articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
#endif

      if (update_pose)
      {
        target_pose->p = effector->getGlobalPose().p;
        target_pose->q = effector->getGlobalPose().q;
#if USE_POSE_DELTA
        reset_fixed_frame_transform();
#endif
      }
    }

    void update_dot_solver()
    {
#if USE_GSL
    }
#else
      PxU8 id;
      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
          jac_dot->update_q_dot(id, it->second.position, it->second.velocity);
        }
      }
      jac_dot->update(); 
      Eigen::VectorXd jac_inv_jac_dot_q_dot = op->jacinv * jac_dot->jac_dot.data * jac_dot->q_dot.qdot.data;
      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
          it->second.jac_inv_jac_dot_q_dot = jac_inv_jac_dot_q_dot(id);
        }
      }
    }
    
    void init_dot_solver(KDL::Tree tree)
    {
      jac_dot = new SimKDLJacDotSolver(tree, fixed_frame, name);
    }
#endif

    void clear()
    {
      uint8_t id;
      for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        id = it->second.id - joint_data_offset;
        if(id >= 0 && id < dofs)
        {
          it->second.clear();
          cache->jointPosition[id] = it->second.position;
          cache->jointVelocity[id] = it->second.velocity;
        }
      }
      articulation->applyCache(*cache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
#if !TF_SUBGROUPS
        gripper->set_global_pose();
#endif
      for(std::map<std::string, SimRevoluteJoint>::iterator it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it) 
      {
        it->second.target_position = it->second.position;
        it->second.clear();
      }
      target_pose->p = effector->getGlobalPose().p;
      target_pose->q = effector->getGlobalPose().q;
      target_twist->linear = PxVec3(0);
      target_twist->angular = PxVec3(0);
#if USE_POSE_DELTA
      reset_fixed_frame_transform();
#endif
    }

    std::future<void> future;

    PxU8 id;
    PxU8 dofs;
    PxU8 joint_data_offset;

    PxU32 jrows;
    PxU32 jcols;

    std::string name;
    std::string fixed_frame;
    
    PxArticulationReducedCoordinate* articulation;
    PxArticulationCache* cache;
    PxArticulationLink* effector;
    
    PxTransform* pose;
    PxTransform* target_pose;
    PxTransform* fixed_root_transform;
    PxTransform* fixed_frame_transform;
    
    PxSpatialVelocity* twist;
    PxSpatialVelocity* target_twist;

    PxSpatialForce* wrench;
  
#if USE_GSL
    SimGSLOperationalSpace* op;
#else
    SimOperationalSpace* op;
#endif

    SimKDLJacDotSolver* jac_dot;

    SimEnabled twist_mode = SimEnabled::eNONE;

    SimGripperData* gripper;
  };

  static std::vector<SimArticulationData*> gArticulationPtrBuffer;

} // namespace sim

#endif // SIM_PHYSICS_DATA_HPP
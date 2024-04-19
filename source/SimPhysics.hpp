#ifndef SIM_PHYSICS_HPP
#define SIM_PHYSICS_HPP

#include <map>
#include <deque>
#include <queue>
#include <vector>

#ifndef CONTACT_REST_OFFSET
  #define CONTACT_REST_OFFSET 0.004f
#endif

#ifndef SUBSTEPS
  #define SUBSTEPS 5.f
#endif

#ifndef SIGMA
  #define SIGMA 0.1f
#endif

#define OCP

#define JOINT_OCP

#define GRIPPER_VISUAL

// #define DYNAMIC_ACTORS

#define GRIPPER_CONVEX

#include "SimMath.hpp"

#include "../source/acados_ocp/include/linear_mass_controller.hpp"

extern void createThrow(const PxTransform& pose, const PxGeometry& geometry, const PxVec3& velocity);
extern void lockActor(PxRigidDynamic* actor);
extern void unlockActor(PxRigidDynamic* actor);

namespace sim
{
  static PxDefaultAllocator		gAllocator;
  static PxDefaultErrorCallback	gErrorCallback;
  static PxFoundation*			gFoundation		= NULL;
  static PxPhysics*				gPhysics		= NULL;
  static PxCooking*				gCooking		= NULL;
  static PxDefaultCpuDispatcher*	gDispatcher		= NULL;
  static PxScene*					gScene			= NULL;
  static PxMaterial*				gMaterial		= NULL;
  static PxArticulationReducedCoordinate*			gArticulation	= NULL;
  static PxMaterial* gGraspMaterial	= NULL;
  static PxMaterial* gObstacleMaterial	= NULL;
  static PxArticulationLink* gLink = NULL;
  static PxTransform* gTargetPose = NULL;
  static PxTransform* gPose = NULL;
  static PxSpatialVelocity* gTwist = NULL;
  static PxArticulationCache* gCache = NULL;
  static PxSpatialForce* gWrench = NULL;
  static PxReal gSeparation = PX_MAX_F32;
  static PxReal gSeparationRaw = 0.0;
  static PxReal gSeparationInv = 0.0;
  static PxShape** gShapes = NULL;
  static PxTransform* gThrowPose = NULL;
  static PxTransform* gFixedFrameTransform = NULL;
  static PxReal gDt = 0.f;
  static PxU8 jOff = 0;
  static PxU8 jDofs = 0;
  static PxReal jScale = 1.f;
  static PxReal jScaleConfig = 1.f;

  static std::map<std::string, PxArticulationJointReducedCoordinate*>* gJoints = NULL;
  static std::map<std::string, SimJointData>* gJointsData = NULL;
  static std::map<std::string, SimLinkData>* gSubgroupLinks = NULL;
  static std::deque<PxRigidDynamic*>* gThrows = NULL;
  static std::deque<PxTransform>* gThrowsTransforms = NULL;
  static std::deque<PxRigidDynamic*>* gThrowsRemove = NULL;
  static std::deque<PxVec3>* gContacts = NULL;
  static std::queue<PxTransform>* gThrowsAdd = NULL;
  static std::map<std::string, PxRigidDynamic*>* gObstacles = NULL;
  static std::map<std::string, PxTransform>* gObstaclesTransforms = NULL;
  static std::queue<std::string>* gObstaclesAdd = NULL;
#ifdef DYNAMIC_ACTORS
  static std::map<std::string, PxRigidDynamic*>* gMeshActors = NULL;
#else
  static std::map<std::string, PxRigidStatic*>* gMeshActors = NULL;
#endif
  static std::map<std::string, SimMeshActorData>* gMeshActorsData = NULL;
  static std::queue<std::string>* gMeshActorsAdd = NULL;
  static std::queue<std::string>* gMeshActorsRemove = NULL;
  static std::queue<std::pair<std::string, PxTransform>>* gMeshActorsModify = NULL;
  static std::string gRoot;

  static SimOperationalSpace* gOperationalSpace = NULL;
  static SimCoefficients* gCoefficients = NULL;
  static SimGraspCoefficients* gGraspCoefficients = NULL;
  static SimThrowsCoefficients* gThrowsCoefficients = NULL;
  static SimTimes* gTimes = NULL;
  static SimCollisionMatrix* gCollisionMatrix = NULL;

  struct SimArticulationData
  {
    SimArticulationData(PxU8 id, PxArticulationReducedCoordinate* articulation, PxArticulationLink* effector, std::string fixed_frame, PxU8 scene_joints):
      id(id),
      articulation(articulation),
      effector(effector),
      fixed_frame(fixed_frame)
    {
      dofs = articulation->getDofs();
      joint_data_offset = scene_joints - dofs;
      name = effector->getName();
      cache = articulation->createCache();
      op = new SimOperationalSpace(articulation->getDofs());
      pose = new PxTransform(effector->getGlobalPose().p, effector->getGlobalPose().q);
      target_pose = new PxTransform(*pose);
      twist = new PxSpatialVelocity();
      fixed_root_transform = new PxTransform(articulation->getRootGlobalPose());
      wrench = new PxSpatialForce();
      wrench->force = PxVec3(0);
      wrench->torque = PxVec3(0);
    };

    void assign()
    {
      jOff = joint_data_offset;
      jDofs = dofs;
      gArticulation = articulation;
      gLink = effector;
      gCache = cache;
      gPose = pose;
      gTargetPose = target_pose;
      gTwist = twist;
      gOperationalSpace = op;
      gFixedFrameTransform = fixed_root_transform;
      gWrench = wrench;
    }

    PxU8 id;
    PxU8 dofs;
    std::string name;
    std::string fixed_frame;
    PxU8 joint_data_offset;
    PxArticulationReducedCoordinate* articulation;
    PxArticulationCache* cache;
    PxArticulationLink* effector;
    SimOperationalSpace* op;
    PxTransform* pose;
    PxTransform* target_pose;
    PxSpatialVelocity* twist;
    PxTransform* fixed_root_transform;
    PxSpatialForce* wrench;
  };

  static std::vector<SimArticulationData*> gArticulationPtrBuffer;

  static LinearMassController* gOcp;
  void SimIkPrepare()
  {
    PxU32 nRows;
    PxU32 nCols;

    gArticulation->copyInternalStateToCache(*gCache, PxArticulationCacheFlag::ePOSITION);
    gArticulation->computeDenseJacobian(*gCache, nRows, nCols);

    Eigen::MatrixXf J(nRows, nCols);
    for (PxU32 i = 0; i < 6; ++i)
    {
      for (PxU32 j = 0; j < nCols; ++j)
      {
        gOperationalSpace->jac(i,j) = gCache->denseJacobian[(nRows - 6 + i)*nCols + j];
      }
    }

    gPose->p = gLink->getGlobalPose().p;
    gPose->q = gLink->getGlobalPose().q;

    gTwist->linear = gLink->getLinearVelocity();
    gTwist->angular = gLink->getAngularVelocity();

    gOperationalSpace->p.update(gPose->p, gTargetPose->p, gTwist->linear);
    gOperationalSpace->o.update(gPose->q, gTargetPose->q, gTwist->angular);
    gOperationalSpace->o.scale(gGraspCoefficients->rotation);
    
  }

  void SimIkStep()
  {
    SimPseudoInverse(&gCoefficients->pinv, gOperationalSpace, gCoefficients->lambda);
    switch(gCoefficients->task)
    {
      case SimTask::eVELOCITY:
        gOperationalSpace->update(gCoefficients->gain);
        break;
      case SimTask::eACCELERATION:
        gOperationalSpace->update(gCoefficients->gain, (0.5f + gGraspCoefficients->damping)*2.f*sqrt(gCoefficients->gain));
        break;
    }

    gLink->addTorque(gCoefficients->wrench*gWrench->torque, PxForceMode::eVELOCITY_CHANGE);
    gLink->addForce(gCoefficients->wrench*gWrench->force, PxForceMode::eVELOCITY_CHANGE);

    PxU8 id;
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      id = it->second.id - jOff;
      if(id >= 0 && id < jDofs)
      {
        switch(gCoefficients->task)
        {
          case SimTask::eVELOCITY:
            gCache->jointVelocity[it->second.id - jOff] =  gOperationalSpace->q_dot(it->second.id - jOff);
            break;
          case SimTask::eACCELERATION:
#ifdef OCP
            gCache->jointVelocity[it->second.id - jOff] =  it->second.velocity + gOcp->horizon()*gOperationalSpace->q_ddot(it->second.id - jOff);
#else
            gCache->jointVelocity[it->second.id - jOff] =  it->second.velocity + gDt*gOperationalSpace->q_ddot(it->second.id - jOff);  
#endif
            break;
        }
      }
    }
    gArticulation->applyCache(*gCache, PxArticulationCacheFlag::eVELOCITY);
  }

  void SimStepPrepare()
  {
    if(jScale != jScaleConfig)
    {
      for(auto it : *gJointsData)
      {
        gJoints->at(it.first)->setMaxJointVelocity(jScaleConfig*it.second.speed_limit);
      }
      jScale = jScaleConfig;
    }

    for(PxU32 i = 0; i < gThrows->size(); ++i)
    {
      gThrowsTransforms->at(i) = gThrows->at(i)->getGlobalPose();
    }

    for(std::map<std::string, SimLinkData>::iterator it = gSubgroupLinks->begin(); it != gSubgroupLinks->end(); ++it)
    {
      for(auto link_shape : it->second.link_shapes)
      {
        link_shape.shape->setLocalPose(it->second.transform*link_shape.origin);
      }
    }
  }

  void SimStep()
  {
#ifdef OCP
    for(float n = 1; n <= SUBSTEPS; ++n)
    {
      gScene->simulate(gOcp->horizon()/SUBSTEPS);
#else
    {
      gScene->simulate(gDt);
#endif
      gScene->fetchResults(true);
    }
  }

  bool SimStepOcp()
  {

#ifndef JOINT_OCP
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      gOcp->x_init[it->second.id] = it->second.position;
      gOcp->x_init[it->second.id+NU] = it->second.velocity;
      gOcp->u_init[it->second.id] = it->second.acceleration;
      gOcp->x_goal[it->second.id] = gJoints->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
      gOcp->x_goal[it->second.id+NU] = gJoints->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
    }

    gOcp->set_initial_state();
    gOcp->set_goal_state();

    if(!gOcp->solve()) return false;

    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      it->second.acceleration = gOcp->u0[it->second.id];
#else    
    double x_lo[NX] = {0.0};
    double x_up[NX] = {0.0};
    double u_lo[NU] = {0.0};
    double u_up[NU] = {0.0};

    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      
      x_lo[0] = gJoints->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).low;
      x_up[0] = gJoints->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).high;
      x_lo[1] = -gJoints->at(it->first)->getMaxJointVelocity();
      x_up[1] = gJoints->at(it->first)->getMaxJointVelocity();
      u_lo[0] = -gJoints->at(it->first)->getDriveParams(PxArticulationAxis::eSWING2).maxForce;
      u_up[0] = gJoints->at(it->first)->getDriveParams(PxArticulationAxis::eSWING2).maxForce;
      
      gOcp->set_state_bounds(x_lo, x_up);
      gOcp->set_control_bounds(u_lo, u_up);
      
      gOcp->x_init[0] = it->second.position;
      gOcp->x_init[1] = it->second.velocity;
      gOcp->u_init[0] = it->second.acceleration;
      gOcp->x_goal[0] = gJoints->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
      gOcp->x_goal[1] = gJoints->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
      
      gOcp->set_initial_state();
      gOcp->set_goal_state();
      
      if(!gOcp->solve()) return false;
      
      it->second.acceleration = gOcp->u0[0];
#endif
      it->second.velocity += gDt*it->second.acceleration;
      it->second.position += gDt*it->second.velocity;

      it->second.velocity_cache = it->second.velocity;
    }

    return true;

  }

  void SimFkStep()
  {
    bool update_pose = false;

    PxU8 id;
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      id = it->second.id - jOff;
      if(id >= 0 && id < jDofs)
      {
        if (it->second.position_ptr != nullptr)
        {
          it->second.position = *it->second.position_ptr;
          it->second.velocity = 0.0;
          it->second.position_ptr = nullptr;
          update_pose = true;
        }
#ifdef OCP
        gCache->jointPosition[it->second.id - jOff] = it->second.position;
        gCache->jointVelocity[it->second.id - jOff] = it->second.velocity;
      }
    }
    gArticulation->applyCache(*gCache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
#else
        it->second.velocity = gJoints->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
        it->second.position = gJoints->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
      }
    }
#endif

    if (update_pose)
    {
      gTargetPose->p = gLink->getGlobalPose().p;
      gTargetPose->q = gLink->getGlobalPose().q;
    }

  }

  void SimStepActors()
  {

#ifdef DYNAMIC_ACTORS
    if(gCoefficients->lock != SimLock::eNONE)
    {
      switch (gCoefficients->lock)
      {
      case SimLock::eON:
        for (auto it : *gMeshActors) lockActor(it.second);
        gCoefficients->lock = SimLock::eNONE;
        break;
      case SimLock::eOFF:
        for (auto it : *gMeshActors) unlockActor(it.second);
        gCoefficients->lock = SimLock::eNONE;
        break;
      }
    }
#endif

    if(gObstaclesAdd->size())
    {
      gScene->addActor(*gObstacles->at(gObstaclesAdd->front()));
      gObstaclesAdd->pop();
    }

    if(gMeshActorsAdd->size())
    {
      gScene->addActor(*gMeshActors->at(gMeshActorsAdd->front()));
      gMeshActorsAdd->pop();
    }

    if(gMeshActorsRemove->size())
    {
      gScene->removeActor(*gMeshActors->at(gMeshActorsRemove->front()));
      gMeshActors->at(gMeshActorsRemove->front())->release();
      gMeshActors->erase(gMeshActorsRemove->front());
      gMeshActorsData->erase(gMeshActorsRemove->front());
      gMeshActorsRemove->pop();
    }

    if(gMeshActorsModify->size())
    {
      gMeshActors->at(gMeshActorsModify->front().first)->setGlobalPose(gMeshActorsModify->front().second);
      gMeshActorsModify->pop();
    }

    for(std::map<std::string, SimMeshActorData>::iterator it = gMeshActorsData->begin(); it != gMeshActorsData->end(); ++it)
    {
      it->second.origin = gMeshActors->at(it->first)->getGlobalPose();
    }

    for(auto it : *gObstacles)
    {
      it.second->setGlobalPose(gObstaclesTransforms->at(it.first));
    }

    if(gThrows->size())
    {
      for(PxU32 i = 0; i < gThrows->size(); ++i)
      {
        PxTransform pose = gThrowsTransforms->at(i);
        pose.p += gThrows->at(i)->getLinearVelocity()*gDt;
        gThrows->at(i)->setGlobalPose(pose);
      }
    }

    if(gThrowsAdd->size())
    {
      float x = (1.f -gThrowsCoefficients->prec)*(-SIGMA + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(2.f*SIGMA))));
      float y = (1.f -gThrowsCoefficients->prec)*(-SIGMA + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(2.f*SIGMA))));
      createThrow(gThrowPose->transform(gThrowsAdd->front()), PxSphereGeometry(0.05f), gThrowsAdd->front().rotate(gThrowsCoefficients->speed*PxVec3(x,y,-1.f)));
      gThrowsAdd->pop();
    }

    if(gThrowsRemove->size())
    {
      gScene->removeActor(*gThrowsRemove->front());
      gThrowsRemove->front()->release();
      gThrowsRemove->pop_front();
    }

    if(gThrows->size())
    {
      if(gThrows->front()->getGlobalPose().p.magnitude() > 5.f)
      {
        gThrowsRemove->push_back(gThrows->front());
        gThrows->pop_front();
        gThrowsTransforms->pop_front();
      }
      for(PxU32 i = 0; i < gThrows->size(); ++i)
      {
        gThrowsTransforms->at(i) = gThrows->at(i)->getGlobalPose();
      }
    }

    while(gContacts->size() > 50)gContacts->pop_front();
    if(gContacts->size())gContacts->pop_front();
  }

  void SimStepIk()
  {
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      SimIkPrepare();
      SimIkStep();
    }
  }

  void SimStepPhysics()
  {
    gTimes->time<void>(SimStepPrepare, &gTimes->step_prep);
    gTimes->time<void>(SimStep, &gTimes->step);
    gTimes->time<void>(SimStepActors, &gTimes->actors);
  }

  void SimStepFk()
  {
    for(auto gArticulationPtr : gArticulationPtrBuffer)
    {
      gArticulationPtr->assign();
      SimFkStep();
    }
  }

} // namespace sim

#endif // SIM_PHYSICS_HPP
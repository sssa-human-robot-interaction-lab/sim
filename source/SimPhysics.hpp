#ifndef SIM_PHYSICS_HPP
#define SIM_PHYSICS_HPP

#include <map>
#include <deque>
#include <queue>
#include <vector>

#ifndef CONTACT_REST_OFFSET
  #define CONTACT_REST_OFFSET 0.002f
#endif

#ifndef SUBSTEPS
  #define SUBSTEPS 5.f
#endif

#define LO -0.1f
#define HI 0.1f

#define OCP

#include "SimMath.hpp"

#include "../source/acados_ocp/include/linear_mass_controller.hpp"

namespace sim
{
  static PxDefaultAllocator		gAllocator;
  static PxDefaultErrorCallback	gErrorCallback;
  static PxFoundation*			gFoundation		= NULL;
  static PxPhysics*				gPhysics		= NULL;
  static PxCooking*				gCooking		= NULL;
  static PxCudaContextManager*	gCudaContextManager = NULL;
  static PxDefaultCpuDispatcher*	gDispatcher		= NULL;
  static PxScene*					gScene			= NULL;
  static PxMaterial*				gMaterial		= NULL;
  static PxMaterial*				gSoftMaterial	= NULL;
  static PxPvd*					gPvd			= NULL;
  static PxArticulationReducedCoordinate*			gArticulation	= NULL;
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

  static std::map<std::string, PxArticulationJointReducedCoordinate*>* gJoints = NULL;
  static std::map<std::string, SimJointData>* gJointsData = NULL;
  static std::map<std::string, SimLinkData>* gSubgroupLinks = NULL;

  static std::deque<PxRigidDynamic*>* gThrows = NULL;
  static std::deque<PxTransform>* gThrowsTransforms = NULL;
  static std::deque<PxRigidDynamic*>* gThrowsRemove = NULL;
  static std::deque<PxVec3>* gContacts = NULL;
  static std::queue<PxTransform>* gThrowsAdd = NULL;
  static PxTransform* gThrowPose = NULL;

  static std::map<std::string, PxRigidDynamic*>* gObstacles = NULL;
  static std::map<std::string, PxTransform>* gObstaclesTransforms = NULL;
  static std::queue<std::string>* gObstaclesAdd = NULL;

  static bool gRunning = true;

  static std::string gRoot;
  static PxTransform* gFixedFrameTransform = NULL;

  static SimOperationalSpace* gOperationalSpace = NULL;
  static SimCoefficients* gCoefficients = NULL;
  static SimThrowsCoefficients* gThrowsCoefficients = NULL;
  static SimMovingAverageFilter* gSeparationsFilter = NULL;
  static SimTimes* gTimes = NULL;

  static SimVector3MovingAverageFilter* gCompenetrationFilter = NULL;

  static PxU8 jOff = 0;
  static PxU8 jDofs = 0;

  static LinearMassController* gOcp;

  PxReal gDt = 0.f;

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
    
  }

  void SimIkStep()
  {
    SimPseudoInverse(&gCoefficients->pinv, gOperationalSpace, gCoefficients->lambda);

    switch(gCoefficients->task)
    {
      case SimTask::eVELOCITY:
      {
        gOperationalSpace->update(gCoefficients->gain);
        break;
      }
      case SimTask::eACCELERATION:
      {
        gOperationalSpace->update(gCoefficients->gain, gCoefficients->damp);
        break;
      }
    }

    gLink->addTorque(gCoefficients->wrench_ff*gWrench->torque, PxForceMode::eVELOCITY_CHANGE);
    gLink->addForce(gCoefficients->wrench_ff*gWrench->force, PxForceMode::eVELOCITY_CHANGE);

    PxU8 id;
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      id = it->second.id - jOff;
      if(id >= 0 && id < jDofs)
      {
        switch(gCoefficients->task)
        {
          case SimTask::eVELOCITY:
          {
            gCache->jointVelocity[it->second.id - jOff] = gOperationalSpace->q_dot(it->second.id - jOff);
            break;
          }
          case SimTask::eACCELERATION:
          {
            gCache->jointVelocity[it->second.id - jOff] = it->second.velocity + gDt*gOperationalSpace->q_ddot(it->second.id - jOff);
            break;
          }
        }
      }
    }
    gArticulation->applyCache(*gCache, PxArticulationCacheFlag::eVELOCITY);
  }

  void SimStepPrepare()
  {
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
#else
    {
#endif
      gScene->simulate(gOcp->horizon()/SUBSTEPS);
      gScene->fetchResults(true);
    }
  }

  void SimStepOcp()
  {
    
    std::vector<double> x_init(LINEAR_MASS_NX);
    std::vector<double> u_init(LINEAR_MASS_NU);
    std::vector<double> x_goal(LINEAR_MASS_NX);
    std::vector<double> u(LINEAR_MASS_NU);

    x_init.assign(x_init.size(), 0.0);
    u_init.assign(u_init.size(), 0.0);
    x_goal.assign(x_goal.size(), 0.0);
    u.assign(u.size(), 0.0);

    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      x_init[it->second.id] = it->second.position;
      x_init[it->second.id+LINEAR_MASS_NU] = it->second.velocity;
      u_init[it->second.id] = 0.0;
      x_goal[it->second.id] = gJoints->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
      x_goal[it->second.id+LINEAR_MASS_NU] = gJoints->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
    }

    gOcp->set_initial_state(x_init, u_init);
    gOcp->set_goal_state(x_goal);

    u = gOcp->solve();

    gScene->lockWrite();
    for(std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
      it->second.acceleration = u[it->second.id];
      it->second.velocity += gDt*it->second.acceleration;
      it->second.position += it->second.velocity*gDt;
    }
    gScene->unlockWrite();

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
#else
        it->second.velocity = gJoints->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
        it->second.position = gJoints->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
#endif
      }
    }

#ifdef OCP
    gArticulation->applyCache(*gCache, PxArticulationCacheFlag::ePOSITION | PxArticulationCacheFlag::eVELOCITY);
#endif

    if (update_pose)
    {
      gTargetPose->p = gLink->getGlobalPose().p;
      gTargetPose->q = gLink->getGlobalPose().q;
    }

  }

  PxRigidDynamic* SimCreateThrow(const PxTransform& pose, const PxGeometry& geometry, const PxVec3& velocity=PxVec3(0))
  {
    PxRigidDynamic* dynamic = gPhysics->createRigidDynamic(pose);
    dynamic->setMass(0.f);
    dynamic->setAngularDamping(0.5f);
    dynamic->setLinearVelocity(velocity);
    PxShape* shape = PxRigidActorExt::createExclusiveShape(*dynamic, geometry, *gSoftMaterial);
    shape->setContactOffset(gThrowsCoefficients->offset);
    gScene->addActor(*dynamic);
    gThrows->push_back(dynamic);
    gThrowsTransforms->push_back(pose);
    return dynamic;
  }

  void SimThrows()
  {
    if(gObstaclesAdd->size())
    {
      gScene->addActor(*gObstacles->at(gObstaclesAdd->front()));
      gObstaclesAdd->pop();
    }

    for(auto it : *gObstacles)it.second->setGlobalPose(gObstaclesTransforms->at(it.first));

    if(gThrows->size())
    {
      for(PxU32 i = 0; i < gThrows->size(); ++i)
      {
        PxTransform pose = gThrowsTransforms->at(i);
        pose.p += gThrows->at(i)->getLinearVelocity()*gDt;
        gThrows->at(i)->setGlobalPose(pose);
      }
    }

    gSeparationInv = 1.f/gSeparation;
    gSeparationsFilter->filter(gSeparationInv);
    gSoftMaterial->setRestitution(-gThrowsCoefficients->restitution*gSeparationsFilter->get());
    gSoftMaterial->setDamping(gThrowsCoefficients->damping*gSeparationsFilter->get());
    gSeparation = 1e3f;

    if(gThrowsAdd->size())
    {
      float x = (1.f -gThrowsCoefficients->prec)*(LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO))));
      float y = (1.f -gThrowsCoefficients->prec)*(LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO))));
      SimCreateThrow(gThrowPose->transform(gThrowsAdd->front()), PxSphereGeometry(0.05f), gThrowsAdd->front().rotate(gThrowsCoefficients->speed*PxVec3(x,y,-1.f)));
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
    gTimes->time(SimStepPrepare, &gTimes->step_prep);
    gTimes->time(SimStep, &gTimes->step);
    gTimes->time(SimThrows, &gTimes->throws);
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
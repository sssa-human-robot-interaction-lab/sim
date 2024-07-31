#ifndef SIM_PHYSICS_HPP
#define SIM_PHYSICS_HPP

#include "SimOptions.h"
#include "SimPhysicsData.hpp"

extern void createThrow(const PxTransform& pose, const PxGeometry& geometry, const PxVec3& velocity);
extern void lockActor(PxRigidDynamic* actor);
extern void unlockActor(PxRigidDynamic* actor);

namespace sim
{

  void SimStepPrepare()
  {
#if DYNAMIC_CONTACT_THRESHOLD
    if(gDynamicContactThreshold != 2.f*gParams->contact_rest_offset && gDynamicContactThreshold >= 0.f)
    {
      gParams->contact_rest_offset = gDynamicContactThreshold/2.f;
      for(auto it : gShapes)  
      {
        it->setRestOffset(gParams->contact_rest_offset);
        it->setContactOffset(2.f*gParams->contact_rest_offset);
      }
    }
#endif

    if(jScale != jScaleConfig)
    {
      for (std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
      {
        it->second.update_state_bounds(jScaleConfig);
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
    *gEnableContactReport = false;
    for(float n = 1; n <= gParams->substeps; ++n)
    {
#if ENABLE_CONTACT_REPORT
      if(n == gParams->substeps) *gEnableContactReport = true;
#endif
#if OCP
      gScene->simulate(gParams->horizon/(float)gParams->substeps);
#else
      gScene->simulate(gDt/(float)gParams->substeps);
#endif
      gScene->fetchResults(true);
    }
  }

  bool SimStepOcp()
  {
    for (std::map<std::string, SimJointData>::iterator it = gJointsData->begin(); it != gJointsData->end(); ++it)
    {
#warning "u_gain to be computed according to stability criteria"
      it->second.solve_ocp(gParams->horizon, gDt, 2.f, false);
    }

    return true;
  }

  void SimStepActors()
  {

#if DYNAMIC_ACTORS
    switch (gGraspCoefficients->lock)
    {
      case SimEnabled::eON:
        for (auto it : *gMeshActors) lockActor(it.second);
        gGraspCoefficients->lock = SimEnabled::eNONE;
        break;
      case SimEnabled::eOFF:
        for (auto it : *gMeshActors) unlockActor(it.second);
        gGraspCoefficients->lock = SimEnabled::eNONE;
        break;
      case SimEnabled::eNONE:
        break;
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
      float x = (1.f -gThrowsCoefficients->prec)*(-0.1f + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(2.f*0.1f))));
      float y = (1.f -gThrowsCoefficients->prec)*(-0.1f + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(2.f*0.1f))));
      createThrow(gThrowPose->transform(gThrowsAdd->front()), PxSphereGeometry(0.05f), gThrowsAdd->front().rotate(gThrowsCoefficients->speed*PxVec3(x,y,-1.f)));
      gThrowsAdd->pop();
    }

    if(gThrowsRemove->size())
    {
      gScene->removeActor(*gThrowsRemove->front());
      gThrowsRemove->front()->release();
      gThrowsRemove->pop_front();
    }

    while (gThrows->size() > 50)
    {
      gScene->removeActor(*gThrows->front());
      gThrows->front()->release();
      gThrows->pop_front();
      gThrowsTransforms->pop_front();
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

    while(gMildContacts->size() > 50)gMildContacts->pop_front();
    if(gMildContacts->size())gMildContacts->pop_front();
  }

  void SimStepIk()
  {
    for(auto articulation_ptr : gArticulationPtrBuffer)
    {
#if IK_ASYNC
      articulation_ptr->solve_ik_async();
    }
    for(auto articulation_ptr : gArticulationPtrBuffer) 
    {
      articulation_ptr->solve_ik_wait();
#else
      articulation_ptr->solve_ik();
#endif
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
      gArticulationPtr->solve_fk();
    }
  }

} // namespace sim

#endif // SIM_PHYSICS_HPP

#ifndef SIM_PHYSICS_HPP
#define SIM_PHYSICS_HPP

#include "SimOptions.h"
#include "SimPhysicsData.hpp"

extern void createThrow(const PxTransform& pose, const PxGeometry& geometry, const PxVec3& velocity);
extern void lockActor(PxRigidDynamic* actor);
extern void unlockActor(PxRigidDynamic* actor);
# if STEP_CALLBACK_INTERNAL
extern void stepCallback(int count);
# endif

namespace sim
{

  void SimStepPrepare()
  {
#if DYNAMIC_CONTACT_THRESHOLD
    if(gDynamicContactThreshold != gParams->contact_offset() && gDynamicContactThreshold >= 0.f)
    {
      gParams->contact_rest_offset = gDynamicContactThreshold/2.f;
      for(auto it : gShapes)  
      {
        it->setRestOffset(gParams->contact_rest_offset);
        it->setContactOffset(gParams->contact_offset());
      }
    }
#endif

    gJointSpeedScale->update();
#if !TF_SUBGROUPS
    gGripperAttachmentScale->update();
    gGripperDriveParams->update();
#endif
    for (auto it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it)
    {
      if(it->second.joint != nullptr) it->second.joint->setDriveTarget(PxArticulationAxis::eSWING2, it->second.target_position);
    }

    for(PxU32 i = 0; i < gThrows->size(); ++i)
    {
      gThrowsTransforms->at(i) = gThrows->at(i)->getGlobalPose();
      gThrowsShadows->at(i)->setGlobalPose(gThrowsTransforms->at(i));
    }
#if TF_SUBGROUPS
    for(std::map<std::string, SimLinkData>::iterator it = gSubgroupLinks->begin(); it != gSubgroupLinks->end(); ++it)
    {
      for(auto link_shape : it->second.link_shapes)
      {
        link_shape.shape->setLocalPose(it->second.transform*link_shape.origin);
      }
    }
#endif
  }

  void SimStep()
  {
#if STEP_CALLBACK_INTERNAL
      stepCallback(0);
#endif
    for(u_int8_t n = 1; n <= gParams->substeps; ++n)
    {
#if OCP
      gScene->simulate(gParams->horizon/(float)gParams->substeps);
#else
      gScene->simulate(gDt/(float)gParams->substeps);
#endif
      gScene->fetchResults(true);
#if STEP_CALLBACK_INTERNAL
      stepCallback(n);
#endif
    }
  }

  bool SimStepOcp()
  {
    for (auto it = gJointPtrs->begin(); it != gJointPtrs->end(); ++it)
    {
      if(!boost::apply_visitor([&](auto&& jdata) {if(jdata->get()) {return jdata->solve_ocp(gParams->horizon, gDt, false);} return true;}, it->second)) return false;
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
#if DYNAMIC_OBSTACLES
      auto it_vel = gObstaclesVelocities->find(it.first);
      if(it_vel != gObstaclesVelocities->end()){
        it.second->setLinearVelocity(gObstaclesVelocities->at(it.first));
      }
      else
      {
        it.second->setLinearVelocity(PxVec3(0.f));
      } 
#endif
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
      createThrow(gThrowPose->transform(gThrowsAdd->front()), PxSphereGeometry(THROW_RADIUS), gThrowsAdd->front().rotate(gThrowsCoefficients->speed*PxVec3(x,y,-1.f)));
      gThrowsAdd->pop();
    }

    if (gThrowsRemove->size())
    {
      gScene->removeActor(*gThrows->front());
      gThrows->front()->release();
      gThrows->pop_front();
      
      gScene->removeActor(*gThrowsShadows->front());
      gThrowsShadows->front()->release();
      gThrowsShadows->pop_front();
      
      gThrowsTransforms->pop_front();
      gThrowsRemove->pop_front();
    }

    if(gThrows->size())
    {
      if(gThrows->front()->getGlobalPose().p.magnitude() > 5.f)
      {
        gThrowsRemove->push_back(gThrows->front());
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
    for(std::map<std::string, SimRevoluteJoint>::iterator it = gRevoluteJoints->begin(); it != gRevoluteJoints->end(); ++it)
    {
      if (it->second.joint == nullptr) continue;
      it->second.joint->setJointPosition(PxArticulationAxis::eSWING2, it->second.position);
      it->second.joint->setJointVelocity(PxArticulationAxis::eSWING2, it->second.velocity);
    }
  }

} // namespace sim

#endif // SIM_PHYSICS_HPP

// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//  * Neither the name of NVIDIA CORPORATION nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS ''AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (c) 2008-2023 NVIDIA Corporation. All rights reserved.
// Copyright (c) 2004-2008 AGEIA Technologies, Inc. All rights reserved.
// Copyright (c) 2001-2004 NovodeX AG. All rights reserved.

#include <ctype.h>
#include <unistd.h>
#include <time.h>
#include <iostream>

#include <PxPhysicsAPI.h>

#include "SimPhysics.hpp"

using namespace physx;
using namespace sim;

class PxContactReportCallback: public PxSimulationEventCallback
{
	void onConstraintBreak(PxConstraintInfo* constraints, PxU32 count)	{ PX_UNUSED(constraints); PX_UNUSED(count); }
	void onWake(PxActor** actors, PxU32 count)							{ PX_UNUSED(actors); PX_UNUSED(count); }
	void onSleep(PxActor** actors, PxU32 count)							{ PX_UNUSED(actors); PX_UNUSED(count); }
	void onTrigger(PxTriggerPair* pairs, PxU32 count)					{ PX_UNUSED(pairs); PX_UNUSED(count); }
	void onAdvance(const PxRigidBody*const*, const PxTransform*, const PxU32) {}
	void onContact(const PxContactPairHeader& pairHeader, const PxContactPair* pairs, PxU32 nbPairs)
	{
#if ENABLE_CONTACT_REPORT
		// PX_UNUSED((pairHeader));
		for(PxU32 i=0;i<nbPairs;i++)
		{
			if(pairs[i].contactCount)
			{
				if(gContactPoints->size() < pairs[i].contactCount) gContactPoints->resize(pairs[i].contactCount);
				pairs[i].extractContacts(&gContactPoints->front(), pairs[i].contactCount);

				for(PxU32 j=0;j<pairs[i].contactCount;j++)
				{						
					if(gContactPoints->at(j).separation <= 0.f) gContacts->push_back(gContactPoints->at(j).position);
#if SHOW_MILD_CONTACTS
					else if(gContactPoints->at(j).separation > 0.f && gContactPoints->at(j).separation < 2.f*gParams->contact_rest_offset) gMildContacts->push_back(gContactPoints->at(j).position);
#endif
				}
			}
		}
#endif
	}
};

static PxFilterFlags word2KillFilter(	PxFilterObjectAttributes attributes0, PxFilterData filterData0,
									PxFilterObjectAttributes attributes1, PxFilterData filterData1,
									PxPairFlags& pairFlags, const void* constantBlock, PxU32 constantBlockSize)
{
	PX_UNUSED(attributes0);
	PX_UNUSED(attributes1);
	PX_UNUSED(constantBlock);
	PX_UNUSED(constantBlockSize);
	gCollisionMatrix->init_stream(filterData0.word1, filterData1.word1, filterData0.word0, filterData1.word0);
	if (SimCheckDisabledCollisionType(filterData0.word0, filterData1.word0))
	{
		gCollisionMatrix->end_stream("TYPE DISABLED");
		return PxFilterFlag::eKILL;
	}
	else if (SimCheckForcedCollisionType(filterData0.word0, filterData1.word0))
	{
		gCollisionMatrix->end_stream("TYPE FORCED");
	}
	else if (gCollisionMatrix->is_disabled(filterData0.word1, filterData1.word1))
	{
		gCollisionMatrix->end_stream("MATRIX DISABLED");
		return PxFilterFlag::eKILL;
	}
	gCollisionMatrix->end_stream("ENABLED");
#if COLLISION_INFO && COUT_COLLISION_INFO
	std::cout << gCollisionMatrix->info.back() << std::endl;
#endif
	pairFlags |= PxPairFlag::eNOTIFY_CONTACT_POINTS;
	pairFlags |= PxPairFlag::eNOTIFY_TOUCH_PERSISTS;
	pairFlags |= PxPairFlag::eCONTACT_DEFAULT;
	return PxFilterFlag::eDEFAULT;
}

void createThrow(const PxTransform& pose, const PxGeometry& geometry, const PxVec3& velocity)
{
	PxRigidDynamic* dynamic = gPhysics->createRigidDynamic(pose);
	dynamic->setMass(0.f);
	dynamic->setLinearVelocity(velocity);
	PxShape* shape = PxRigidActorExt::createExclusiveShape(*dynamic, geometry, *gObstacleMaterial);
	shape->setSimulationFilterData(PxFilterData(SimActorType::eTHROW, 0, 0, 0));
	shape->setRestOffset(gParams->contact_rest_offset);
	shape->setContactOffset(gParams->contact_offset());
	gScene->addActor(*dynamic);
	gThrows->push_back(dynamic);
	gThrowsTransforms->push_back(pose);
	PxRigidStatic* shadow = gPhysics->createRigidStatic(pose);
	PxShape* shadow_shape = PxRigidActorExt::createExclusiveShape(*shadow, geometry, *gObstacleMaterial);
	shadow_shape->setSimulationFilterData(PxFilterData(SimActorType::eTHROW, 0, 0, 0));
	shadow_shape->setRestOffset(gParams->contact_rest_offset);
	shadow_shape->setContactOffset(gParams->contact_offset());
	gScene->addActor(*shadow);
	gThrowsShadows->push_back(shadow);
}

void lockActor(PxRigidDynamic* actor)
{
	PxRigidDynamicLockFlags flags = PxRigidDynamicLockFlag::eLOCK_LINEAR_X | PxRigidDynamicLockFlag::eLOCK_LINEAR_Y | PxRigidDynamicLockFlag::eLOCK_LINEAR_Z | PxRigidDynamicLockFlag::eLOCK_ANGULAR_X | PxRigidDynamicLockFlag::eLOCK_ANGULAR_Y | PxRigidDynamicLockFlag::eLOCK_ANGULAR_Z;
	actor->setRigidDynamicLockFlags(flags);
	actor->setMass(0);
}

void unlockActor(PxRigidDynamic* actor)
{
	PxRigidDynamicLockFlags flags;
	actor->setRigidDynamicLockFlags(flags);
	actor->setMass(1e-3f);
}

bool initPhysics()
{
	gFoundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);

#if USE_PVD
	gPvd = PxCreatePvd(*gFoundation);
	PxPvdTransport* transport = PxDefaultPvdSocketTransportCreate(PVD_HOST, 5425, 100);
	if(!gPvd->connect(*transport,PxPvdInstrumentationFlag::eALL))
	{
		gInitStream = "could not connect to PVD!";
		return false;
	}
#endif

#if OMNI_PVD
	gOmniPvd = PxCreateOmniPvd(*gFoundation);
	if (!gOmniPvd)
	{
		gInitStream = "could not create PxOmniPvd!";
		return false;
	}
	OmniPvdWriter* omniWriter = gOmniPvd->getWriter();
	if (!omniWriter)
	{
		gInitStream = "could not get an instance of PxOmniPvdWriter!";
		return false;
	}
	OmniPvdFileWriteStream* fStream = gOmniPvd->getFileWriteStream();
	if (!fStream)
	{
		gInitStream = "could not get an instance of PxOmniPvdFileWriteStream!";
		return false;
	}
	fStream->setFileName(gOmniPvdPath.c_str());
	omniWriter->setWriteStream(static_cast<OmniPvdWriteStream*>(fStream));
#endif

#if USE_CUDA
	PxCudaContextManagerDesc cudaContextManagerDesc;
	gCudaContextManager = PxCreateCudaContextManager(*gFoundation, cudaContextManagerDesc, PxGetProfilerCallback());
	if (gCudaContextManager && !gCudaContextManager->contextIsValid())
	{
		gCudaContextManager->release();
		gCudaContextManager = NULL;
		gInitStream = "failed to initialize cuda context.";
		return false;
	}
#endif

	PxTolerancesScale scale;
#if OMNI_PVD && USE_PVD
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale, true, gPvd, gOmniPvd);
#elif OMNI_PVD
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale, true, NULL, gOmniPvd);
#elif USE_PVD
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale, true, gPvd);
#else
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale, true);
#endif

#if OMNI_PVD
	if (gPhysics->getOmniPvd())
	{
		if (!gPhysics->getOmniPvd()->startSampling())
		{
			gInitStream = "could not start OmniPvd sampling!";
			return false;
		}
	}
	else
	{
		gInitStream = "could not start OmniPvd sampling!";
		return false;
	}
#endif

#if USE_PVD
	PxInitExtensions(*gPhysics, gPvd);
#endif

	PxCookingParams params(scale);

#if USE_CUDA
	params.buildGPUData = true;
	params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_CLEAN_MESH;
	params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_ACTIVE_EDGES_PRECOMPUTE;
#endif

	gCooking = PxCreateCooking(PX_PHYSICS_VERSION, *gFoundation, params);

	PxSceneDesc sceneDesc(gPhysics->getTolerancesScale());

#if USE_CUDA
	if (!sceneDesc.cudaContextManager)
		sceneDesc.cudaContextManager = gCudaContextManager;
	
	sceneDesc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
#else
#if !USE_PCM
	sceneDesc.flags.clear(PxSceneFlag::eENABLE_PCM);
#endif
#endif

	gDispatcher = PxDefaultCpuDispatcherCreate(SIM_THREADS, NULL, PxDefaultCpuDispatcherWaitForWorkMode::eYIELD_THREAD);
	sceneDesc.cpuDispatcher = gDispatcher;

	sceneDesc.filterShader	= word2KillFilter;
#if ENABLE_CONTACT_REPORT
	sceneDesc.simulationEventCallback = new PxContactReportCallback;
#endif

#if USE_CUDA
	sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
	sceneDesc.gpuMaxNumPartitions = 8;
#endif

	sceneDesc.limits.maxNbActors = 32;
	sceneDesc.solverType = PxSolverType::ePGS;

	gScene = gPhysics->createScene(sceneDesc);

#if USE_PVD
	PxPvdSceneClient* pvdClient = gScene->getScenePvdClient();
	if(pvdClient)
	{
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
	}
	else
	{
		gInitStream = "could not get an instance of PxPvdSceneClient!";
		return false;
	}
#endif
	gStaticAggregate = gPhysics->createAggregate(32, 32, PxGetAggregateFilterHint(PxAggregateType::eSTATIC, false));

	gMaterial = gPhysics->createMaterial(0.f, 0.f, 0.f);
	gMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, false);
	gMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gMaterial->setFrictionCombineMode(PxCombineMode::eMAX);
	gMaterial->setRestitutionCombineMode(PxCombineMode::eMAX);

	gObstacleMaterial = gPhysics->createMaterial(0.f, 0.f, 1.f);
	gObstacleMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, true);
	gObstacleMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gObstacleMaterial->setRestitutionCombineMode(PxCombineMode::eMAX);

	gGraspMaterial = gPhysics->createMaterial(1.f, 1.f, 0.0f);
	gGraspMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, false);
	gGraspMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gGraspMaterial->setFrictionCombineMode(PxCombineMode::eMAX);

  gJointsData = new std::map<std::string, SimJointData>();
	gSubgroupLinks = new std::map<std::string, SimLinkData>();
	gRevoluteJoints = new std::map<std::string, SimRevoluteJoint>();

	gThrows = new std::deque<PxRigidDynamic*>();
	gThrowsShadows = new std::deque<PxRigidStatic*>();
	gThrowsTransforms = new std::deque<PxTransform>();
	gThrowsRemove = new std::deque<PxRigidDynamic*>();
	gThrowsAdd = new std::queue<PxTransform>();
	gThrowPose = new PxTransform(PxIdentity);

	gContacts = new std::deque<PxVec3>();
	gMildContacts = new std::deque<PxVec3>();
	gContactPoints = new std::vector<PxContactPairPoint>();

	gFixedFrameTransform = new PxTransform(PxIdentity);
	
	gCoefficients = new SimCoefficients(gParams->horizon);
	gGraspCoefficients = new SimGraspCoefficients();
	gThrowsCoefficients = new SimThrowsCoefficients();

	gObstaclesTransforms = new std::map<std::string, PxTransform>();
#if DYNAMIC_OBSTACLES
	gObstaclesVelocities = new std::map<std::string, PxVec3>();
	gObstacles = new std::map<std::string, PxRigidDynamic*>();
#else
	gObstacles = new std::map<std::string, PxRigidStatic*>();
#endif
	gObstaclesAdd = new std::queue<std::string>();

#if DYNAMIC_ACTORS
	gMeshActors = new std::map<std::string, PxRigidDynamic*>();
#else
	gMeshActors = new std::map<std::string, PxRigidStatic*>();
#endif
	gMeshActorsData = new std::map<std::string, SimMeshActorData>();
	gMeshActorsAdd = new std::queue<std::string>();
	gMeshActorsRemove = new std::queue<std::string>();
	gMeshActorsModify = new std::queue<std::pair<std::string, PxTransform>>();

	gTimes = new SimTimes();	

	gJointSpeedScale = new SimReconfigurable<PxReal>(1.f);
	gGripperAttachmentScale = new SimReconfigurable<PxReal>(0.f);
	gGripperDriveParams = new SimReconfigurable<std::pair<PxReal, PxReal>>(std::make_pair(10.f, 1.f));

	return true;
}

bool stepPhysics()
{
	gTimes->time<void>(SimStepIk, &gTimes->ik);
	gTimes->time<void>(SimStepPhysics, &gTimes->px);
#if OCP
	return gTimes->time<bool>(SimStepOcp, &gTimes->ocp);
#else
	return true;
#endif
}

void cleanupPhysics()
{
	PX_RELEASE(gStaticAggregate);
	PX_RELEASE(gCooking);
	PX_RELEASE(gScene);
	PX_RELEASE(gDispatcher);
	PX_RELEASE(gPhysics);
#if USE_CUDA
	PX_RELEASE(gCudaContextManager);
#endif
#if USE_PVD
	PxCloseExtensions();
#endif
#if OMNI_PVD
	PX_RELEASE(gOmniPvd);
#endif
	PX_RELEASE(gFoundation);
}

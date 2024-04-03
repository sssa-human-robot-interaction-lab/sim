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

class PxContactModification : public PxContactModifyCallback
{
	public:

    	void onContactModify(PxContactModifyPair* const pairs, PxU32 count){}

};

class PxContactReportCallback: public PxSimulationEventCallback
{
	void onConstraintBreak(PxConstraintInfo* constraints, PxU32 count)	{ PX_UNUSED(constraints); PX_UNUSED(count); }
	void onWake(PxActor** actors, PxU32 count)							{ PX_UNUSED(actors); PX_UNUSED(count); }
	void onSleep(PxActor** actors, PxU32 count)							{ PX_UNUSED(actors); PX_UNUSED(count); }
	void onTrigger(PxTriggerPair* pairs, PxU32 count)					{ PX_UNUSED(pairs); PX_UNUSED(count); }
	void onAdvance(const PxRigidBody*const*, const PxTransform*, const PxU32) {}
	void onContact(const PxContactPairHeader& pairHeader, const PxContactPair* pairs, PxU32 nbPairs)
	{
		PX_UNUSED((pairHeader));
		std::vector<PxContactPairPoint> contactPoints;

		PxVec3 contactCompenetration;

		for(PxU32 i=0;i<nbPairs;i++)
		{
			PxU32 contactCount = pairs[i].contactCount;
			if(contactCount)
			{
				contactPoints.resize(contactCount);
				pairs[i].extractContacts(&contactPoints[0], contactCount);

				for(PxU32 j=0;j<contactCount;j++)
				{	
					
					// store minimum separation (also negative, i.e. compenetration)
					if(contactPoints[j].separation < gSeparationRaw) gSeparationRaw = contactPoints[j].separation;
					
					// store minimum separation (lower bounded)
					// if(contactPoints[j].separation < gSeparation && contactPoints[j].separation > 0) gSeparation = contactPoints[j].separation;
					// else if (contactPoints[j].separation <= 1e-5f) gSeparation = 1e-5f;
					
					// store contact points (only if actual compenetration occurs)
					if(contactPoints[j].separation < 0) gContacts->push_back(contactPoints[j].position);

					// store contact normals (weighted by compenetration)
					// if(contactPoints[j].separation < CONTACT_REST_OFFSET)
					// {
					// 	contactCompenetration += contactPoints[j].separation / contactCount * contactPoints[j].normal;
					// }

				}
			}
		}

		// filter weighted compenetrations
		// gCompenetrationFilter->filter(contactCompenetration);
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
	if (filterData0.word2 == filterData1.word2)
		return PxFilterFlag::eKILL;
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
	shape->setRestOffset(CONTACT_REST_OFFSET);
  gScene->addActor(*dynamic);
  gThrows->push_back(dynamic);
  gThrowsTransforms->push_back(pose);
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

void initPhysics(std::vector<int> cpus)
{
	gFoundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, gErrorCallback);
	gPvd = PxCreatePvd(*gFoundation);
	PxPvdTransport* transport = PxDefaultPvdSocketTransportCreate("127.0.0.1", 5425, 10);
	gPvd->connect(*transport,PxPvdInstrumentationFlag::eALL);

	// initialize cuda
	PxCudaContextManagerDesc cudaContextManagerDesc;
	gCudaContextManager = PxCreateCudaContextManager(*gFoundation, cudaContextManagerDesc, PxGetProfilerCallback());
	if (gCudaContextManager && !gCudaContextManager->contextIsValid())
	{
		gCudaContextManager->release();
		gCudaContextManager = NULL;
		printf("Failed to initialize cuda context.\n");
	}

	PxTolerancesScale scale;
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale, true, gPvd);
	PxInitExtensions(*gPhysics, gPvd);

	PxCookingParams params(scale);
	params.buildGPUData = true;

    gCooking = PxCreateCooking(PX_PHYSICS_VERSION, *gFoundation, params);

	PxSceneDesc sceneDesc(gPhysics->getTolerancesScale());
	// sceneDesc.gravity = PxVec3(0.0f, -9.81f, 0.0f);

	if (!sceneDesc.cudaContextManager)
		sceneDesc.cudaContextManager = gCudaContextManager;

	sceneDesc.flags |= PxSceneFlag::eENABLE_GPU_DYNAMICS;
	sceneDesc.flags |= PxSceneFlag::eENABLE_PCM;
	
	if(cpus.size() > 1)
	{
		physx::PxU32 affinityMasks[cpus.size() - 1];
		for (int i = 0; i < cpus.size() - 1; i++)
		{
			affinityMasks[i] = 1 << cpus[i + 1];
		}
		gDispatcher = PxDefaultCpuDispatcherCreate(cpus.size() - 1, affinityMasks);
	}
	else
	{
		gDispatcher = PxDefaultCpuDispatcherCreate(0, NULL);
	}

	sceneDesc.cpuDispatcher	= gDispatcher;
	sceneDesc.filterShader	= word2KillFilter;
	sceneDesc.contactModifyCallback = new PxContactModification;
	sceneDesc.simulationEventCallback = new PxContactReportCallback;

	sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
	sceneDesc.gpuMaxNumPartitions = 8;

	sceneDesc.limits.maxNbActors = 32;

	sceneDesc.solverType = PxSolverType::ePGS;

	gScene = gPhysics->createScene(sceneDesc);
	PxPvdSceneClient* pvdClient = gScene->getScenePvdClient();
	if(pvdClient)
	{
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
	}

	gMaterial = gPhysics->createMaterial(0.f, 0.f, 0.f);
	gMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, true);
	gMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gMaterial->setFrictionCombineMode(PxCombineMode::eMAX);
	gMaterial->setRestitutionCombineMode(PxCombineMode::eMAX);

	gObstacleMaterial = gPhysics->createMaterial(0.f, 0.f, 1.f);
	gObstacleMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, true);
	gObstacleMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gObstacleMaterial->setRestitutionCombineMode(PxCombineMode::eMAX);

	gGraspMaterial = gPhysics->createMaterial(1.f, 1.f, 0.0f);
	gGraspMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, true);
	gGraspMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, false);
	gGraspMaterial->setFrictionCombineMode(PxCombineMode::eMAX);

  gWrench = new PxSpatialForce();

  gJoints = new std::map<std::string, PxArticulationJointReducedCoordinate*>();
  gJointsData = new std::map<std::string, SimJointData>();
	gSubgroupLinks = new std::map<std::string, SimLinkData>();

	gThrows = new std::deque<PxRigidDynamic*>();
	gThrowsTransforms = new std::deque<PxTransform>();
	gThrowsRemove = new std::deque<PxRigidDynamic*>();
	gContacts = new std::deque<PxVec3>();
	gThrowsAdd = new std::queue<PxTransform>();
	gThrowPose = new PxTransform(PxIdentity);

	gFixedFrameTransform = new PxTransform(PxIdentity);
  gCoefficients = new SimCoefficients();
	gThrowsCoefficients = new SimThrowsCoefficients();

	gObstacles = new std::map<std::string, PxRigidDynamic*>();
	gObstaclesTransforms = new std::map<std::string, PxTransform>();
	gObstaclesAdd = new std::queue<std::string>();

#ifdef DYNAMIC_ACTORS
	gMeshActors = new std::map<std::string, PxRigidDynamic*>();
#else
	gMeshActors = new std::map<std::string, PxRigidStatic*>();
#endif
	gMeshActorsData = new std::map<std::string, SimMeshActorData>();
	gMeshActorsAdd = new std::queue<std::string>();
	gMeshActorsRemove = new std::queue<std::string>();
	gMeshActorsModify = new std::queue<std::pair<std::string, PxTransform>>();

	gTimes = new SimTimes();
	
}

void stepPhysics()
{
  gTimes->time(SimStepIk, &gTimes->ik);
  gTimes->time(SimStepPhysics, &gTimes->px);
#ifdef OCP
  gTimes->time(SimStepOcp, &gTimes->ocp);
#endif
  gTimes->time(SimStepFk, &gTimes->fk);	
}

void cleanupPhysics()
{
  PX_RELEASE(gCooking);
	PX_RELEASE(gScene);
	PX_RELEASE(gDispatcher);
	PX_RELEASE(gPhysics);
	PxPvdTransport* transport = gPvd->getTransport();
	gPvd->release();
	transport->release();
	PxCloseExtensions();
	gCudaContextManager->release();
	PX_RELEASE(gFoundation);
}

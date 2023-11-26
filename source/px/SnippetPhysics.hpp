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

// ****************************************************************************
// This snippet demonstrates how to setup triangle meshes with SDFs.
// ****************************************************************************

#include <ctype.h>
#include <unistd.h>
#include <time.h>
#include <map>
#include <deque>
#include <queue>
#include <vector>
#include <iostream>

#include <Eigen/Eigenvalues>

#include <PxPhysicsAPI.h>

#include "../SimMath.hpp"

#define LO -0.1f
#define HI 0.1f

using namespace physx;
using namespace sim;

static PxDefaultAllocator		gAllocator;
static PxDefaultErrorCallback	gErrorCallback;
static PxFoundation*			gFoundation		= NULL;
static PxPhysics*				gPhysics		= NULL;
static PxCooking*				gCooking		= NULL;
static PxCudaContextManager*	gCudaContextManager = NULL;
static PxDefaultCpuDispatcher*	gDispatcher		= NULL;
static PxScene*					gScene			= NULL;
static PxMaterial*				gMaterial		= NULL;
static PxPvd*					gPvd			= NULL;
static PxArticulationReducedCoordinate*			gArticulation	= NULL;
static PxArticulationJointReducedCoordinate* gJoint = NULL;
static PxArticulationLink* gLink = NULL;
static PxTransform* gTargetPose = NULL;
static PxTransform* gPose = NULL;
static PxSpatialVelocity* gTwist = NULL;
static PxArticulationCache* gCache = NULL;
static PxSpatialForce* gWrench = NULL;
static PxReal gSeparation = PX_MAX_F32;
static PxReal gSeparationInv = 0.0;

static std::map<std::string, uint8_t>* gMapId = NULL;
static std::map<std::string, float>* gAngles = NULL;
static std::map<std::string, float>* gSpeed = NULL;
static std::map<std::string, float>* gAccel = NULL;
static std::map<std::string, PxArticulationJointReducedCoordinate*>* gMap = NULL;
static std::map<std::string, PxArticulationLink*>* gLinkMap = NULL;

static std::deque<PxRigidDynamic*>* gThrows = NULL;
static std::deque<PxTransform>* gThrowsTransforms = NULL;
static std::deque<PxRigidDynamic*>* gThrowsRemove = NULL;
static std::deque<PxVec3>* gThrowsContacts = NULL;
static std::queue<PxTransform>* gThrowsAdd = NULL;
static PxTransform* gThrowPose = NULL;

static std::queue<float>* gTimeStepMsec = NULL;

static bool gRunning = true;

static std::string gRoot;
static PxTransform* gFixedFrameTransform = NULL;

static SimOperationalSpace* gOperationalSpace = NULL;
static SimCoefficients* gCoefficients = NULL;
static SimMovingAverageFilter* gSeparationsFilter = NULL;

static PxRigidDynamic* createDynamic(const PxTransform& t, const PxGeometry& geometry, const PxVec3& velocity=PxVec3(0))
{
	PxRigidDynamic* dynamic = gPhysics->createRigidDynamic(t);
	dynamic->setMass(0.f);
	dynamic->setAngularDamping(0.5f);
	dynamic->setLinearVelocity(velocity);
	PxShape* shape = PxRigidActorExt::createExclusiveShape(*dynamic, geometry, *gMaterial);
	shape->setContactOffset(0.2f);
	gScene->addActor(*dynamic);
	gThrows->push_back(dynamic);
	gThrowsTransforms->push_back(t);
	return dynamic;
}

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

		for(PxU32 i=0;i<nbPairs;i++)
		{
			PxU32 contactCount = pairs[i].contactCount;
			if(contactCount)
			{
				contactPoints.resize(contactCount);
				pairs[i].extractContacts(&contactPoints[0], contactCount);

				for(PxU32 j=0;j<contactCount;j++)
				{
					if(contactPoints[j].separation < gSeparation && contactPoints[j].separation > 0) gSeparation = contactPoints[j].separation;
					else if (contactPoints[j].separation < 0) gSeparation = 1e-6f;					
					if(contactPoints[j].separation < 0) gThrowsContacts->push_back(contactPoints[j].position);
				}
			}
		}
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
	if (filterData0.word2 == filterData1.word2 && filterData0.word3 == filterData1.word3)
		return PxFilterFlag::eKILL;
	pairFlags |= PxPairFlag::eNOTIFY_CONTACT_POINTS;
	pairFlags |= PxPairFlag::eNOTIFY_TOUCH_PERSISTS;
	pairFlags |= PxPairFlag::eCONTACT_DEFAULT;
	return PxFilterFlag::eDEFAULT;
}

void setupFiltering(PxShape* shape, PxU32 filterGroup, PxU32 filterMask)
{
    PxFilterData filterData;
    filterData.word0 = filterGroup; // word0 = own ID
    filterData.word1 = filterMask;  // word1 = ID mask to filter pairs that trigger a contact callback
    shape->setSimulationFilterData(filterData);
}

void initPhysics(bool /*interactive*/)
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
	sceneDesc.flags |= PxSceneFlag::eREQUIRE_RW_LOCK;

	PxU32 numCores = PxThread::getNbPhysicalCores();
	gDispatcher = PxDefaultCpuDispatcherCreate(numCores == 0 ? 0 : numCores - 1);
	sceneDesc.cpuDispatcher	= gDispatcher;
	sceneDesc.filterShader	= word2KillFilter;
	sceneDesc.contactModifyCallback = new PxContactModification;
	sceneDesc.simulationEventCallback = new PxContactReportCallback;

	sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
	sceneDesc.gpuMaxNumPartitions = 8;

	sceneDesc.limits.maxNbActors = 32;

	sceneDesc.solverType = PxSolverType::eTGS;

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
	gMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, true);

  gWrench = new PxSpatialForce();

  gMap = new std::map<std::string, PxArticulationJointReducedCoordinate*>();
  gLinkMap = new std::map<std::string, PxArticulationLink*>();
  gMapId = new std::map<std::string, uint8_t>();
  gAngles = new std::map<std::string, float>();
  gSpeed = new std::map<std::string, float>();

	gThrows = new std::deque<PxRigidDynamic*>();
	gThrowsTransforms = new std::deque<PxTransform>();
	gThrowsRemove = new std::deque<PxRigidDynamic*>(); 
	gThrowsContacts = new std::deque<PxVec3>();
	gThrowsAdd = new std::queue<PxTransform>();
	gThrowPose = new PxTransform(PxIdentity);

	gFixedFrameTransform = new PxTransform(PxIdentity);

}

Eigen::IOFormat format(3, 0, ", ", "\n");

void stepPhysics(bool /*interactive*/)
{

	gScene->lockWrite();
	gScene->lockRead();

	std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();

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

	gOperationalSpace->dp = gTargetPose->p - gLink->getGlobalPose().p;
  gOperationalSpace->dq = gLink->getGlobalPose().q.getConjugate()*gTargetPose->q;
	if(gOperationalSpace->dq.w < 0) gOperationalSpace->dq*=-1.f;
	gOperationalSpace->dq.toRadiansAndUnitAxis(gOperationalSpace->angle, gOperationalSpace->axis);
  gOperationalSpace->dr = gLink->getGlobalPose().rotate(gOperationalSpace->angle*gOperationalSpace->axis);

	SimPseudoInverse(&gCoefficients->pinv, &gOperationalSpace->jac, &gOperationalSpace->jacinv, gCoefficients->lambda);

	gOperationalSpace->update(gCoefficients->gain);

  gSeparation = PX_MAX_F32;

	for(std::map<std::string, u_int8_t>::iterator it = gMapId->begin(); it != gMapId->end(); ++it)
	{
		gMap->at(it->first)->setJointVelocity(PxArticulationAxis::eSWING2, gOperationalSpace->qvec(gMapId->at(it->first)));
	}
	gArticulation->updateKinematic(PxArticulationKinematicFlag::eVELOCITY);

	gLink->addTorque(gCoefficients->scale*gWrench->torque, PxForceMode::eVELOCITY_CHANGE);
	gLink->addForce(gCoefficients->scale*gWrench->force, PxForceMode::eVELOCITY_CHANGE);

	gScene->simulate(gCoefficients->dt);
	gScene->fetchResults(true);

  for(std::map<std::string, PxArticulationJointReducedCoordinate*>::iterator it = gMap->begin(); it != gMap->end(); ++it)
  {
		gAngles->at(it->first) = gMap->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
    gSpeed->at(it->first) = gMap->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
  }
  *gPose = gLink->getGlobalPose();
  gTwist->angular = gLink->getAngularVelocity();
  gTwist->linear = gLink->getLinearVelocity();

	gSeparationInv = 1.f/gSeparation;
	gSeparationsFilter->filter(gSeparationInv);
  gMaterial->setRestitution(-gCoefficients->rest*gSeparationsFilter->get());
  gMaterial->setDamping(gCoefficients->rest*gSeparationsFilter->get());

	if(gThrowsAdd->size())
	{
		float x = (1.f -gCoefficients->prec)*(LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO))));
		float y = (1.f -gCoefficients->prec)*(LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO))));
		createDynamic(gThrowPose->transform(gThrowsAdd->front()), PxSphereGeometry(0.1f), gThrowsAdd->front().rotate(PxVec3(x,y,-1.f))*1.f);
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
		if(gThrows->front()->getGlobalPose().p.magnitude() > 10.f)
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

	if(gThrowsContacts->size())gThrowsContacts->pop_front();

	std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();

	gTimeStepMsec->push(std::chrono::duration_cast<std::chrono::microseconds>(end - begin).count()/1000.f);
	if (gTimeStepMsec->size() > 100) gTimeStepMsec->pop();

	gScene->unlockRead();
	gScene->unlockWrite();

  usleep(1000);
}

void keyPress(unsigned char key, const PxTransform& camera)
{
	switch(toupper(key))
	{
		case ' ':	
			float x = LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO)));
			float y = LO + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(HI-LO)));
			createDynamic(camera, PxSphereGeometry(0.1f), camera.rotate(PxVec3(x,y,-1.f))*1.f);
			break;
	}
}

void cleanupPhysics(bool /*interactive*/)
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

	printf("\nBye!\n");
}

int snippetMain(int, const char*const*)
{
#ifdef RENDER_SNIPPET
	extern void renderLoop();
	renderLoop();
#else
  while(gRunning)
  {
		stepPhysics(false);
  }
	cleanupPhysics(false);
#endif

	return 0;
}

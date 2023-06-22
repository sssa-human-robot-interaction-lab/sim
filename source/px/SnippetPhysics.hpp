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

#include <Eigen/Dense>

#include <PxPhysicsAPI.h>

using namespace physx;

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
static PxTransform* gPose = NULL;
static PxSpatialVelocity* gTwist = NULL;
static PxArticulationCache* gCache = NULL;

static std::map<std::string, float>* gAngles = NULL;
static std::map<std::string, float>* gSpeed = NULL;
static std::map<std::string, float>* gDamp = NULL;
static std::map<std::string, PxArticulationJointReducedCoordinate*>* gMap = NULL;

static bool gRunning = true;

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

	PxU32 numCores = PxThread::getNbPhysicalCores();
	gDispatcher = PxDefaultCpuDispatcherCreate(numCores == 0 ? 0 : numCores - 1);
	sceneDesc.cpuDispatcher	= gDispatcher;
	sceneDesc.filterShader	= word2KillFilter;

	sceneDesc.broadPhaseType = PxBroadPhaseType::eGPU;
	sceneDesc.gpuMaxNumPartitions = 8;

	sceneDesc.solverType = PxSolverType::eTGS;

	gScene = gPhysics->createScene(sceneDesc);
	PxPvdSceneClient* pvdClient = gScene->getScenePvdClient();
	if(pvdClient)
	{
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
	}

	gMaterial = gPhysics->createMaterial(0.5f, 0.5f, 0.f);

  gMap = new std::map<std::string, PxArticulationJointReducedCoordinate*>();
  gAngles = new std::map<std::string, float>();
  gSpeed = new std::map<std::string, float>();
  gDamp = new std::map<std::string, float>();
}

void stepPhysics(bool /*interactive*/)
{
	const PxReal dt = 1.0f / 100.f;

  int rows = gAngles->size();
  int cols = gArticulation->getDofs();

  PxU32 nRow(rows);
  PxU32 nCol(cols);

  gArticulation->computeDenseJacobian(*gCache, nRow, nCol);

  Eigen::MatrixXf J(nRow, nCol);
  for (PxU32 i = 0; i < nRow; ++i)
  {
    for (PxU32 j = 0; j < nCol; ++j)
    {
      J(i,j) = gCache->denseJacobian[i*nCol + j];
    }
  }

  Eigen::MatrixXf jac = J.block(nRow-rows, 0, rows, cols);

  Eigen::JacobiSVD<Eigen::MatrixXf> svd(jac, Eigen::ComputeThinU | Eigen::ComputeThinV);

  PxVec3 f = gPose->p - gLink->getGlobalPose().p;
  PxQuat tau = gLink->getGlobalPose().q * gPose->getInverse().q;
  if(tau.w >= 0)
    tau *= -1;

  gLink->addForce(10.f*f, PxForceMode::eFORCE);
  gLink->addTorque(10.f*PxVec3(tau.x,tau.y,tau.z), PxForceMode::eFORCE);

  int i = 0;
  for(std::map<std::string, PxArticulationJointReducedCoordinate*>::iterator it = gMap->begin(); it != gMap->end(); ++it)
  {
    gAngles->at(it->first) = gMap->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
    gSpeed->at(it->first) = gMap->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
    gMap->at(it->first)->setDrive(PxArticulationAxis::eSWING2, 0.0, 0.1f*exp(-svd.singularValues()(i)*svd.singularValues()(i)), PX_MAX_F32);
    i++;
  }

  PxRigidBodyExt::updateMassAndInertia(*gLink, 1.f);

  gTwist->angular = gLink->getLinearVelocity();
  gTwist->linear = gLink->getAngularVelocity();

	gScene->simulate(dt);
	gScene->fetchResults(true);

  usleep(1000);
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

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
#include <vector>
#include <iostream>

#include <Eigen/Eigenvalues>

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
static PxTransform* gTargetPose = NULL;
static PxTransform* gPose = NULL;
static PxSpatialVelocity* gTwist = NULL;
static PxArticulationCache* gCache = NULL;
static PxSpatialForce* gWrench = NULL;
static float gSeparation = PX_MAX_F32;

static std::map<std::string, float>* gAngles = NULL;
static std::map<std::string, float>* gSpeed = NULL;
static std::map<std::string, float>* gDamp = NULL;
static std::map<std::string, PxArticulationJointReducedCoordinate*>* gMap = NULL;
static std::map<std::string, PxArticulationLink*>* gLinkMap = NULL;
static std::map<std::string, PxShape*>* gShape = NULL;

static bool gRunning = true;
static bool gUpdateCoefficients = false;

struct SimCoefficients
{
	PxReal kpf = 5.f;
	PxReal kdf = 5.f;
	PxReal kpt = 2.f;
	PxReal kdt = 0.5f;
	PxReal ldamp = 0.1f;
	PxReal ldampexp = 0.0001f;
	PxReal edamp = 10.f;
	PxReal edampexp = 0.0001f;
	PxReal cstiff = 10.f;
	PxReal cstiffexp = 1.f;
	PxReal cdamp = 10.f;
	PxReal dt = 0.02f;
	PxReal mass = 1.f;
	PxReal ee_mass = 1.f;
	PxReal rdamp = 1.f;
};

static SimCoefficients* gCoefficients = NULL;

class PxContactModification : public PxContactModifyCallback
{
	public:


    	void onContactModify(PxContactModifyPair* const pairs, PxU32 count)
		{
		}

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
							if(contactPoints[j].separation < gSeparation) gSeparation = contactPoints[j].separation;
						}
				}
		}
		// gMaterial->setRestitution(-0.1f);
		// gMaterial->setDamping(0.1f);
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
	sceneDesc.contactModifyCallback = new PxContactModification;
	sceneDesc.simulationEventCallback = new PxContactReportCallback;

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

	gMaterial = gPhysics->createMaterial(0.f, 0.f, 0.f);
	gMaterial->setFlag(PxMaterialFlag::eDISABLE_FRICTION, true);
	gMaterial->setFlag(PxMaterialFlag::eCOMPLIANT_CONTACT, true);

  gMap = new std::map<std::string, PxArticulationJointReducedCoordinate*>();
  gLinkMap = new std::map<std::string, PxArticulationLink*>();
  gShape = new std::map<std::string, PxShape*>();
  gAngles = new std::map<std::string, float>();
  gSpeed = new std::map<std::string, float>();
  gDamp = new std::map<std::string, float>();
  gWrench = new PxSpatialForce();
  
}

void stepPhysics(bool /*interactive*/)
{

  PxU32 nRows;
  PxU32 nCols;
  
  gArticulation->computeDenseJacobian(*gCache, nRows, nCols);

  Eigen::MatrixXf J(nRows, nCols);
  for (PxU32 i = 0; i < nRows; ++i)
  {
    for (PxU32 j = 0; j < nCols; ++j)
    {
      J(i,j) = gCache->denseJacobian[i*nCols + j];
    }
  }

  Eigen::MatrixXf jac = J.block(nRows-6, 0, 6, nCols);

  Eigen::VectorXf s = jac.transpose().colwise().sum();

  for (int i = 0; i < 6; i++)
  {
	s(i) = 1.f / s(i); 
  }

  Eigen::JacobiSVD<Eigen::MatrixXf> svd(jac, Eigen::ComputeFullV);


  Eigen::VectorXf sig = Eigen::VectorXf::Zero(nCols);

  for(int i = 0; i < nCols; i++)
  {
  	sig(i) = svd.singularValues()(i);
	if(sig(i) < 0.01f)
	  sig(i) = 0.01f;
	sig(i) = 1.f/sig(i);
  }

  Eigen::MatrixXf V = svd.matrixV();

  for(int i = 0; i < V.rows(); i++)
  {
  	for(int j = 0; j < V.cols(); j++)
	{
		V(i,j) = abs(1.f/log(V(i,j)*V(i,j)))*sig(j);
	}
  }

  Eigen::VectorXf v = V.rowwise().sum();

  float vmin = v.minCoeff();
  float vmax = v.maxCoeff();

  for (int i = 0; i < v.size(); i++)
  {
	v(i) = (v(i) - vmin)/(vmax - vmin); 
  }

  float k = sig.maxCoeff()/sig.minCoeff();

  v = v*k;

  PxVec3 f = gCoefficients->kpf*(gTargetPose->p - gLink->getGlobalPose().p) - gCoefficients->kdf*gTwist->linear;
  PxQuat dq = gLink->getGlobalPose().q * gTargetPose->getInverse().q;
  if(dq.w >= 0)
    dq *= -1.f;
  PxVec3 tau = gCoefficients->kpt*(dq.getImaginaryPart()) - gTwist->angular;

  gLink->addForce(f, PxForceMode::eFORCE);
  gLink->addTorque(tau, PxForceMode::eFORCE);

  gWrench->force = f;
  gWrench->torque = tau;

  int i = 0;
  for(std::map<std::string, PxArticulationJointReducedCoordinate*>::iterator it = gMap->begin(); it != gMap->end(); ++it)
  {
    gAngles->at(it->first) = gMap->at(it->first)->getJointPosition(PxArticulationAxis::eSWING2);
    gSpeed->at(it->first) = gMap->at(it->first)->getJointVelocity(PxArticulationAxis::eSWING2);
	gDamp->at(it->first) = gCoefficients->edamp*(1.f - exp(-gCoefficients->edampexp*v(i)*v(i)));
	gDamp->at(it->first) += gCoefficients->ldamp*(1.f - exp(-gCoefficients->ldampexp*pow(-1.f + 2.f * (gAngles->at(it->first) - gMap->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).low)/
	(gMap->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).high - gMap->at(it->first)->getLimitParams(PxArticulationAxis::eSWING2).low),6)));
    gMap->at(it->first)->setDrive(PxArticulationAxis::eSWING2, 0.f, gDamp->at(it->first), PX_MAX_F32);
	i++;
  }

  *gPose = gLink->getGlobalPose();
  gTwist->angular = gLink->getAngularVelocity();
  gTwist->linear = gLink->getLinearVelocity();

  if(gUpdateCoefficients)
  {
	gUpdateCoefficients = false;
	for(std::map<std::string, PxArticulationLink*>::iterator it = gLinkMap->begin(); it != gLinkMap->end(); ++it)
	{
	  gLinkMap->at(it->first)->setLinearDamping(gCoefficients->rdamp);
	  gLinkMap->at(it->first)->setAngularDamping(gCoefficients->rdamp);
	  PxRigidBodyExt::updateMassAndInertia(*gLinkMap->at(it->first), gCoefficients->mass);
	}
	PxRigidBodyExt::updateMassAndInertia(*gLink, gCoefficients->ee_mass);
  }

  gSeparation = PX_MAX_F32;

  gScene->simulate(gCoefficients->dt);
  gScene->fetchResults(true);

  gMaterial->setRestitution(-gCoefficients->cstiff*exp(-gCoefficients->cstiffexp*gSeparation*gSeparation));
  gMaterial->setDamping(gCoefficients->cdamp*exp(-gCoefficients->cstiffexp*gSeparation*gSeparation));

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

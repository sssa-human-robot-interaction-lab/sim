#ifndef SIM_PHYSICS_HPP
#define SIM_PHYSICS_HPP

#include "px/SnippetPhysicsRender.hpp"

static void SimInitRigids(PxArray<PxVec3> particles)
{
	PxCudaContextManager* cudaContextManager = gScene->getCudaContextManager();
	if (cudaContextManager == NULL)
		return;

	const PxU32 numParticles = particles.size();
	const PxReal stretchStiffness = 10000.f;
	const PxReal shearStiffness = 100.f;
	const PxReal springDamping = 0.001f;

	// Material setup
	PxPBDMaterial* defaultMat = gPhysics->createPBDMaterial(0.8f, 0.05f, 1e+6f, 0.001f, 0.5f, 0.005f, 0.05f, 0.f, 0.f);

	PxPBDParticleSystem *particleSystem = gPhysics->createPBDParticleSystem(*cudaContextManager);
	gParticleSystem = particleSystem;

	// General particle system setting
	const PxReal particleMass = 10.f / numParticles;
	particleSystem->setContactOffset(0.02f);
	particleSystem->setParticleContactOffset(0.02f);

	gScene->addActor(*particleSystem);

  PxParticleRigidBufferHelper* rigidBuffers = PxCreateParticleRigidBufferHelper(1, numParticles, cudaContextManager);

  PxVec4* positionInvMass = cudaContextManager->allocPinnedHostBuffer<PxVec4>(numParticles);
	PxVec4* velocity = cudaContextManager->allocPinnedHostBuffer<PxVec4>(numParticles);

  for (int i = 0; i < numParticles; ++i)
  {
    positionInvMass[i] = PxVec4(particles[i].x, particles[i].y, particles[i].z, particleMass);
    velocity[i] = PxVec4(0.0f);
  }

	rigidBuffers->addRigid(PxVec3(0.0f),PxQuat(PxIdentity),INFINITY,positionInvMass,positionInvMass,numParticles);

	ExtGpu::PxParticleBufferDesc bufferDesc;
	bufferDesc.maxParticles = numParticles;
	bufferDesc.numActiveParticles = numParticles;
	bufferDesc.positions = positionInvMass;
	bufferDesc.velocities = velocity;

	const PxParticleRigidDesc& rigidDesc = rigidBuffers->getParticleRigidDesc();

	gRigidBuffer = physx::ExtGpu::PxCreateAndPopulateParticleRigidBuffer(bufferDesc, rigidDesc, cudaContextManager);
	gParticleSystem->addParticleBuffer(gRigidBuffer);

	rigidBuffers->release();

	cudaContextManager->freePinnedHostBuffer(positionInvMass);
	cudaContextManager->freePinnedHostBuffer(velocity);
}

#endif
#include "SimAPI.h"

int main(int argc, char** argv)
{

    physx::PxDefaultAllocator allocator{};
    physx::PxDefaultErrorCallback errorCallback{};

    const auto foundation = PxCreateFoundation(PX_PHYSICS_VERSION, allocator, errorCallback);
    const auto physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, physx::PxTolerancesScale(), true, nullptr);

    PxArray<PxVec3> particles = SimGetParticlesRigid(0.01f, "/home/penzo/Desktop/forearm.stl");

    std::cout << "Number of particles: " << particles.size() << std::endl;

    std::cout << "It works!" << std::endl;
    
    return 0;
}
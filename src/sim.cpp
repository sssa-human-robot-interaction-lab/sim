#include "SimAPI.h"

using namespace sim;

int main(int argc, char** argv)
{
    initPhysics();

    PxArray<PxVec3> particles = SimGetParticlesRigid(0.05f, "/home/penzo/Desktop/forearm.stl");

    SimInitRigids(particles);
    
    extern void renderLoop();
	  renderLoop();

    return 0;
}
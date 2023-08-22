#ifndef SIM_MATH_H
#define SIM_MATH_H

#include "PxPhysicsAPI.h"

using namespace physx;
using namespace Eigen;

namespace sim
{

float SimQuaternionDistance(PxQuat q0, PxQuat q1)
{
    PxQuat q = q1*q0.getConjugate();
    return 2 * atan2(q.getImaginaryPart().magnitude(),q.w);
};

} // namespace sim

#endif // SIM_MATH_H
#ifndef SIM_MATH_H
#define SIM_MATH_H

#include "SimData.hpp"

using namespace physx;
using namespace Eigen;

namespace sim
{
    PxVec3 SimClamp (PxVec3 x, float norm)
    {
        return PxVec3(std::max(-norm, std::min(x.x, norm)),
                      std::max(-norm, std::min(x.y, norm)),
                      std::max(-norm, std::min(x.z, norm)));
    }

    float SimClamp(float x, float lo, float hi)
    {
        return std::max(lo, std::min(x, hi));
    }

    float SimClamp(float x, float norm)
    {
        return std::max(-norm, std::min(x, norm));
    }

    template <typename T>
    std::vector<T> SimClamp(std::vector<T> x, float norm)
    {
        std::vector<T> y;
        for (auto i : x)
        {
            y.push_back(SimClamp(i, norm));
        }
        return y;
    }

    float SimQuaternionDistance(PxQuat q0, PxQuat q1)
    {
        PxQuat q = q1*q0.getConjugate();
        return 2 * atan2(q.getImaginaryPart().magnitude(),q.w);
    };

    struct SimComputeGainsResult
    {
        float stiffness = 0.f;
        float damping = 0.f;
        float damping_scalar = 0.f;
    };

    SimComputeGainsResult SimComputeGains(SimTask task, float k, float damping_scalar, float dt) 
    {
        SimComputeGainsResult result;
        switch (task)
        {
            case SimTask::eVELOCITY:
                if (k > 4.f / (dt * dt))
                {
                    result.stiffness = 4.f / (dt * dt);
                }
                else
                {
                    result.stiffness = k;
                }
                break;
            case SimTask::eACCELERATION:
                if (k > 2.f / (dt * dt))
                {
                    result.stiffness = 2.f / (dt * dt);
                    result.damping = 2.f * sqrt(k);
                }
                else
                {
                    result.stiffness = k;
                    float damping_lo = 2.f * sqrt(k);
                    float damping_hi = sqrt(16.f/(dt * dt) - 4.f * k);
                    if (damping_lo < damping_hi)
                    {
                        result.damping = damping_lo + damping_scalar * (damping_hi - damping_lo);
                        result.damping_scalar = damping_scalar;
                    }
                    else
                    {
                        result.damping = damping_hi;
                        result.damping_scalar = 0.f;
                    }
                }
                break;
        }
        
        return result;
    }

    void SimPseudoInverse(SimOperationalSpace* op, float nu, float s_zero)
    {

        op->svd.compute(op->jac, Eigen::ComputeFullU | Eigen::ComputeFullV);
    
        if (nu == 0.f)
        {
            op->jacinv = op->svd.matrixV()*op->svd.singularValues().asDiagonal().inverse()*op->svd.matrixU().transpose();
            return;
        }

        float s, s_square, s_cube;
        op->sigmainv.setZero();

        for (PxU32 i = 0; i < op->dofs; ++i)
        {
            s = op->svd.singularValues()(i);
            s_square = s*s;
            s_cube = s_square*s;
            op->sigmainv(i,i) = (s_square + nu*s + 2.f)/(s_cube + nu*s_square + 2.f*s + 2.f*s_zero);
        }

        op->jacinv = op->svd.matrixV()*op->sigmainv*op->svd.matrixU().transpose();
#if NULL_SPACE
        op->jac = op->svd.matrixU()*op->sigmainv.inverse()*op->svd.matrixV().transpose();
#endif

    }

    class SimMovingAverageFilter 
    {
        public:
            SimMovingAverageFilter(int numSamples) {
                numSamples_ = numSamples;
                samples_.resize(numSamples_);
                sum_ = 0.0;
                        avg_ = 0.0;
            }

            void filter(float input) {
                sum_ -= samples_[currentIndex_];
                samples_[currentIndex_] = input;
                sum_ += input;
                currentIndex_ = (currentIndex_ + 1) % numSamples_;
                avg_ = sum_ / numSamples_;
            }

            float get() {
                return avg_;
            }

            float getGtZero() {
                return avg_ > 0.f ? avg_ : 0.f;
            }

        private:
            int numSamples_;
            std::vector<float> samples_;
            int currentIndex_ = 0;
            float sum_;
                float avg_;
    };

    class SimVector3MovingAverageFilter {
        
        public:
            SimVector3MovingAverageFilter(int numSamples) {
                x_ = new SimMovingAverageFilter(numSamples);
                y_ = new SimMovingAverageFilter(numSamples);
                z_ = new SimMovingAverageFilter(numSamples);
            }

            void filter(PxVec3 input) {
                x_->filter(input.x);
                y_->filter(input.y);
                z_->filter(input.z);
            }

            PxVec3 get() {
                return PxVec3(x_->get(), y_->get(), z_->get());
            }

            PxVec3 getGtZero() {
                return PxVec3(x_->getGtZero(), y_->getGtZero(), z_->getGtZero());
            }

        private:
            SimMovingAverageFilter* x_;
            SimMovingAverageFilter* y_;
            SimMovingAverageFilter* z_;
    };

} // namespace sim

#endif // SIM_MATH_H
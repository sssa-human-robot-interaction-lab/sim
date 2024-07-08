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

    void SimPseudoInverse(enum SimInv* pinv, SimOperationalSpace* op, const float lambda, float sigmaz = 0.01f)
    {

        op->svd.compute(op->jac, Eigen::ComputeFullU | Eigen::ComputeFullV);
    
        Eigen::VectorXf sigma = op->svd.singularValues();

        if (lambda == 0.f)
        {
            op->jacinv = op->svd.matrixV()*sigma.asDiagonal().inverse()*op->svd.matrixU().transpose();
            return;
        }

        float lambdasq = lambda*lambda;	
        float sigmasq, sigmac;
        Eigen::MatrixXf sigmainv(6,6);
        sigmainv.setZero();

        for (PxU32 i = 0; i < 6; ++i)
        {
            sigmasq = sigma(i)*sigma(i);
            sigmac = sigmasq*sigma(i);
            switch (*pinv)
            {
                case SimInv::eDAMPED:
                    sigmainv(i,i) = sigma(i)/(sigmasq + lambdasq);
                    break;
                case SimInv::eSVF:
                    sigmainv(i,i) = (sigmasq + lambda*sigma(i) + 2.f)/(sigmac + lambda*sigmasq + 2.f*sigma(i) + sigmaz);
                    break;
                case SimInv::eEXP:
                    if (sigma(i) > 0.f)sigmainv(i,i) = 1.f/sigma(i)*(1.f - exp(-lambda*sigmasq));
                    break;
                case SimInv::eTAN:
                    if (sigma(i) > 0.f)sigmainv(i,i) = 1.f/sigma(i)*tanh(lambda*sigmasq);
            }
        }

        op->jacinv.setZero();

        op->jacinv = op->svd.matrixV()*sigmainv*op->svd.matrixU().transpose();

#if NULL_SPACE
        op->jac = op->svd.matrixU()*sigmainv.inverse()*op->svd.matrixV().transpose();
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
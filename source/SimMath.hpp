#ifndef SIM_MATH_HPP
#define SIM_MATH_HPP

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

#if !USE_GSL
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

        for (PxU32 i = 0; i < 6; ++i)
        {
            s = op->svd.singularValues()(i);
            s_square = s*s;
            s_cube = s_square*s;
            // op->sigmainv(i,i) = (s_square + nu*s + 2.f)/(s_cube + nu*s_square + 2.f*s + 2.f*s_zero);
            op->sigmainv(i,i) = (s_square + nu*s + 1.0)/(s_cube + nu*s_square + s + s_zero);
        }

        op->jacinv = op->svd.matrixV()*op->sigmainv*op->svd.matrixU().transpose();
    }
#else
    void SimGSLPseudoInverse(SimGSLOperationalSpace* op, double nu, double s_zero)
    {
        gsl_matrix_set_zero(op->Up);

        for (PxU32 i = 0; i < 6; ++i)
        {
            for (PxU32 j = 0; j < op->dofs; ++j)
            {
                gsl_matrix_set(op->Up, i, j, gsl_matrix_get(op->jac, i, j));
            }
        }

        gsl_linalg_SV_decomp(op->Up, op->V, op->S, op->work);

        for (PxU32 i = 0; i < 6; ++i)
        {
            for (PxU32 j = 0; j < 6; ++j)
            {
                gsl_matrix_set(op->U, i, j, gsl_matrix_get(op->Up, i, j));
            }
        }

        double s, s_square, s_cube, s_inv;
        for (PxU32 i = 0; i < 6; ++i)
        {
            s = gsl_vector_get(op->S, i);
            s_square = s * s;
            s_cube = s_square * s;
            // s_inv = (s_square + nu * s + 2.0) / (s_cube + nu * s_square + 2.0 * s + 2.0 * s_zero);
            s_inv = (s_square + nu * s + 1.f) / (s_cube + nu * s_square + s + s_zero);
            gsl_matrix_set(op->sigmainv, i, i, s_inv);
#if NULL_SPACE
            gsl_matrix_set(op->sigma, i, i, 1.f / s_inv);
#endif
        }

        gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.f, op->V, op->sigmainv, 0.f, op->temp_dofs_6);

        gsl_blas_dgemm(CblasNoTrans, CblasTrans, 1.f, op->temp_dofs_6, op->U, 0.f, op->jacinv);

        gsl_blas_dgemm(CblasNoTrans, CblasTrans, 1.f, op->sigma, op->V, 0.f, op->temp_6_dofs);

        gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.f, op->U, op->temp_6_dofs, 0.f, op->jac);

    }
#endif
} // namespace sim

#endif // SIM_MATH_H
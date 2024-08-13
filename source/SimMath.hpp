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

    void SimGSLPseudoInverse(SimGSLOperationalSpace* op, double nu, double s_zero)
    {
        gsl_matrix* Up = gsl_matrix_alloc(op->dofs, op->dofs);
        gsl_matrix_set_zero(Up);

        gsl_matrix* V = gsl_matrix_alloc(op->dofs, op->dofs);
        gsl_vector* S = gsl_vector_alloc(op->dofs);

        gsl_vector* work = gsl_vector_alloc(op->dofs);
        gsl_matrix* temp = gsl_matrix_alloc(op->dofs, 6);

        for (PxU32 i = 0; i < 6; ++i)
        {
            for (PxU32 j = 0; j < op->dofs; ++j)
            {
                gsl_matrix_set(Up, i, j, gsl_matrix_get(op->jac, i, j));
            }
        }

        gsl_linalg_SV_decomp(Up, V, S, work);

        gsl_matrix* U = gsl_matrix_alloc(6, 6);
        for (PxU32 i = 0; i < 6; ++i)
        {
            for (PxU32 j = 0; j < 6; ++j)
            {
                gsl_matrix_set(U, i, j, gsl_matrix_get(Up, i, j));
            }
        }

        double s, s_square, s_cube;
        for (PxU32 i = 0; i < 6; ++i)
        {
            s = gsl_vector_get(S, i);
            s_square = s * s;
            s_cube = s_square * s;
            gsl_matrix_set(op->sigmainv, i, i, (s_square + nu * s + 2.0) / (s_cube + nu * s_square + 2.0*s + 2.0*s_zero));
        }

        gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.0, V, op->sigmainv, 0.0, temp);

        gsl_blas_dgemm(CblasNoTrans, CblasTrans, 1.0, temp, U, 0.0, op->jacinv);

        gsl_matrix_free(U);
        gsl_matrix_free(V);
        gsl_vector_free(S);
        gsl_vector_free(work);
        gsl_matrix_free(temp);
    }

} // namespace sim

#endif // SIM_MATH_H
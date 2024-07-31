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

    void SimGSLPseudoInverse(SimGSLOperationalSpace* op, double nu, double s_zero)
    {
        gsl_matrix* V = gsl_matrix_alloc(op->dofs, op->dofs);
        gsl_vector* S = gsl_vector_alloc(op->dofs);
        gsl_vector* work = gsl_vector_alloc(op->dofs);

        gsl_matrix* temp = gsl_matrix_alloc(op->dofs, 6);
        
        // Perform SVD
        gsl_linalg_SV_decomp(op->jac, V, S, work);

        double s, s_square, s_cube;
        gsl_matrix_set_zero(op->sigmainv);

        for (PxU32 i = 0; i < op->dofs; ++i)
        {
            s = gsl_vector_get(S, i);
            s_square = s * s;
            s_cube = s_square * s;
            gsl_matrix_set(op->sigmainv, i, i, (s_square + nu * s + 2.0) / (s_cube + nu * s_square + 2.0*s + 2.0*s_zero));
        }

        // V * sigmainv
        gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.0, V, op->sigmainv, 0.0, temp);

        // (V * sigmainv) * U^T
        gsl_blas_dgemm(CblasNoTrans, CblasTrans, 1.0, temp, op->jac, 0.0, op->jacinv);

    #if NULL_SPACE
        gsl_matrix* sigmainv_inv = gsl_matrix_alloc(op->dofs, op->dofs);
        gsl_matrix_set_zero(sigmainv_inv);
        
        for (PxU32 i = 0; i < op->dofs; ++i)
        {
            gsl_matrix_set(sigmainv_inv, i, i, 1.0 / gsl_matrix_get(op->sigmainv, i, i));
        }

        // U * sigmainv_inv
        gsl_blas_dgemm(CblasNoTrans, CblasNoTrans, 1.0, op->jac, sigmainv_inv, 0.0, temp);

        // (U * sigmainv_inv) * V^T
        gsl_blas_dgemm(CblasNoTrans, CblasTrans, 1.0, temp, V, 0.0, op->jac);

        gsl_matrix_free(sigmainv_inv);
    #endif

        gsl_matrix_free(V);
        gsl_vector_free(S);
        gsl_vector_free(work);
        gsl_matrix_free(temp);
    }

} // namespace sim

#endif // SIM_MATH_H
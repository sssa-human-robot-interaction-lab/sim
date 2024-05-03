/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * The 2-Clause BSD License
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.;
 */


// standard
#include <stdio.h>
#include <stdlib.h>
// acados
#include "acados/utils/print.h"
#include "acados/utils/math.h"
#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"
#include "acados_solver_linear_mass.h"

// blasfeo
#include "blasfeo/include/blasfeo_d_aux_ext_dep.h"

#define NX     LINEAR_MASS_NX
#define NU     LINEAR_MASS_NU
#define NBX0   LINEAR_MASS_NBX0

class LinearMassController
{
    private:
        linear_mass_solver_capsule *acados_ocp_capsule = nullptr;
        ocp_nlp_solver *nlp_solver = nullptr;
        ocp_nlp_config *nlp_config = nullptr;
        ocp_nlp_dims *nlp_dims = nullptr;
        ocp_nlp_in *nlp_in = nullptr;
        ocp_nlp_out *nlp_out = nullptr;
        void *nlp_opts = nullptr;

        int N;

    public:

        double u0[NU] = {0.0};
        double x_init[NX] = {0.0};
        double x_goal[NX] = {0.0};
        double u_init[NU] = {0.0};

        LinearMassController(float Tf, int N):
            N(N)
        {
            acados_ocp_capsule = linear_mass_acados_create_capsule();
            double new_time_steps[N];
            for (int i = 0; i < N; i++)
            {
                new_time_steps[i] = Tf / (float)N;
            }

            int status = linear_mass_acados_create_with_discretization(acados_ocp_capsule, N, new_time_steps);

            if (status)
            {
                printf("linear_mass_acados_create() returned status %d. Exiting.\n", status);
                exit(1);
            }

            nlp_config = linear_mass_acados_get_nlp_config(acados_ocp_capsule);
            nlp_dims = linear_mass_acados_get_nlp_dims(acados_ocp_capsule);
            nlp_in = linear_mass_acados_get_nlp_in(acados_ocp_capsule);
            nlp_out = linear_mass_acados_get_nlp_out(acados_ocp_capsule);
            nlp_solver = linear_mass_acados_get_nlp_solver(acados_ocp_capsule);
            nlp_opts = linear_mass_acados_get_nlp_opts(acados_ocp_capsule);
        
        };
        
        ~LinearMassController()
        {
            int status = linear_mass_acados_free(acados_ocp_capsule);
            if (status)
            {
                printf("linear_mass_acados_free() returned status %d. Exiting.\n", status);
                exit(1);
            }
            status = linear_mass_acados_free_capsule(acados_ocp_capsule);
            if (status)
            {
                printf("linear_mass_acados_free_capsule() returned status %d. Exiting.\n", status);
                exit(1);
            }
        };

        void set_initial_state()
        {
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "lbx", x_init);
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "ubx", x_init);
            for (int i = 0; i < N; i++)
            {
                ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, i, "x", x_init);
                ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, i, "u", u_init);
            }
        };

        void set_goal_state()
        {
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, N, "lbx", x_goal);
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, N, "ubx", x_goal);
        };

        void set_goal_state(double* x_lo, double* x_up)
        {
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, N, "lbx", x_lo);
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, N, "ubx", x_up);
        };

        void set_state_bounds(double* x_lo, double* x_up)
        {
            for (int i = 0; i < N; i++)
            {
                ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, i, "lbx", x_lo);
                ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, i, "ubx", x_up);
            }
        };

        void set_control_bounds(double* u_lo, double* u_up)
        {
            for (int i = 0; i < N; i++)
            {
                ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, i, "lbu", u_lo);
                ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, i, "ubu", u_up);
            }
        };

        bool solve()
        {
            if (linear_mass_acados_solve(acados_ocp_capsule) == ACADOS_SUCCESS) 
            {
                ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 0, "u", u0);
                return true;
            }
            else
            {
                return false;
            }
        };

        double msec()
        {
            double elapsed_time;
            ocp_nlp_get(nlp_config, nlp_solver, "time_tot", &elapsed_time);
            return elapsed_time*1000.0;
        };

        double horizon()
        {
            return N * nlp_in->Ts[0];
        };

        int nodes()
        {
            return nlp_dims->N;
        };

};
/**
 * @file   pmp.h
 * @brief  Pontryagin Minimum Principle optimizer.
 */

#ifndef PMP_H
#define PMP_H

#include "costate.h"
#include <stdint.h>

/* ---- Public types ---------------------------------------------------- */

typedef enum{
    PMP_OK              = 0,    /* Feasible optimal candidate found. */
    PMP_FALLBACK        = 1,    /* No feasible candidate, chose closest to p_req. */
    PMP_ERR_BAD_INPUT   = 2,    /* NULL pointer or non-finite input. */
} pmp_status_t;

typedef struct {
    float soc_bat;  /* Battery State of Charge        [-] */
    float soc_sc;   /* Supercapacitor State of Charge [-] */
    float temp_bat; /* Battery temperature            [degC] */
    float t_env;    /* Ambient temperature            [degC] */
    float p_req;    /* Demanded load power            [W] */
    float f;        /* Forecasted average power       [kW] */
} pmp_in_t;

typedef struct {
    float p_bat;            /* Optimal battery power. [W]*/
    float lambda_sc;        /* Optimal co-state value. */
    int32_t idx;            /* Optimal battery power index. */
    pmp_status_t status;    /* PMP optimization status. */
} pmp_out_t;


/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Pontryagin Minimum Principle optimizer discrete step.
 *
 * @param   in    HESS states as input, along with forecasted average power and requested load power.
 * @param   est   Optimal supercapacitor co-state (lambda_sc) estimation.
 * @param   out   Optimizer output.
 * @param   h     Optional array of N_CAND floats receiving each candidate's Hamiltonian (INFINITY if infeasible), or NULL.
 * @return        Optimizer status.
 */
pmp_status_t pmp_step(const pmp_in_t *in, const costate_estimator_t *est, pmp_out_t *out, float *h);

#endif /* PMP_H */

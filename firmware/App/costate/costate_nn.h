/**
 * @file   costate_nn.h
 * @brief  4->64->64->64->1 MLP co-state estimator.
 */

#ifndef COSTATE_NN_H
#define COSTATE_NN_H

#include "costate.h"
#include <stddef.h>

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Evaluate lambda_sc from the neural network.
 *
 * @param  q    4D query {soc_bat [-], soc_sc [-], temp_bat [degC], f [kW]},
 *              already clamped to the neural network box.
 * @param  ctx  Unused (pass NULL).
 * @return      Estimated supercapacitor co-state lambda_sc [-].
 */
float costate_nn_eval(const float q[4], void *ctx);

/** @brief Build a ready-to-use costate_estimator_t bound to the NN backend. */
static inline costate_estimator_t costate_nn_estimator(void)
{
    return (costate_estimator_t){.eval = costate_nn_eval, .ctx = NULL};
}

#endif /* COSTATE_NN_H */

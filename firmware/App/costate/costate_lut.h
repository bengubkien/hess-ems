/**
 * @file   costate_lut.h
 * @brief  4D multilinear interpolation backend for the 16-bit co-state table.
 */

#ifndef COSTATE_LUT_H
#define COSTATE_LUT_H

#include "costate.h"
#include <stddef.h>

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Evaluate lambda_sc from the 9x31x26x26 int16 look-up table.
 *
 * @param  q    4D query {soc_bat [-], soc_sc [-], temp_bat [degC], f [kW]},
 *              already clamped to the table box [in_lo, in_hi].
 * @param  ctx  Unused (pass NULL).
 * @return      Interpolated supercapacitor co-state lambda_sc [-].
 */
float costate_lut_eval(const float q[4], void *ctx);

/** @brief Build a ready-to-use costate_estimator_t bound to the 4D LUT backend. */
static inline costate_estimator_t costate_lut_estimator(void)
{
    return (costate_estimator_t){.eval = costate_lut_eval, .ctx = NULL};
}

#endif /* COSTATE_LUT_H */

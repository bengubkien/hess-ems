/**
 * @file   costate.h
 * @brief  Strategy interface for pluggable supercapacitor co-state estimators.
 *
 * Decouples the DA-PMP optimizer from the co-state backend (4D LUT, neural
 * network, or unit-test mock). Pure C11, no HAL dependencies.
 */

#ifndef COSTATE_H
#define COSTATE_H

/* ---- Public types ---------------------------------------------------- */

/**
 * @brief  Co-state evaluation callback.
 *
 * @param  q    Clamped 4D query {soc_bat [-], soc_sc [-], temp_bat [degC], f [kW]}.
 * @param  ctx  Optional estimator context (NULL for stateless backends).
 * @return      Estimated supercapacitor co-state lambda_sc [-].
 */
typedef float (*costate_fn_t)(const float q[4], void *ctx);

/** @brief Bundled co-state estimator callback and context. */
typedef struct {
    costate_fn_t eval;  /* Co-state callback (must be non-NULL).    */
    void *ctx;          /* Optional context pointer (or NULL).      */
} costate_estimator_t;

#endif /* COSTATE_H */

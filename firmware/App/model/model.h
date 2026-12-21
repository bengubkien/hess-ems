/**
 * @file   model.h
 * @brief  Integrated model for the battery pack, supercapacitor bank and converter losses.
 *
 */

#ifndef MODEL_H
#define MODEL_H

#include <math.h>
#include <stdbool.h>
#include "fast_math.h"
#include "params.h"

/* ---- Public types ---------------------------------------------------- */

typedef struct {
    float soc_bat;  /* Battery State of Charge          [-] */
    float soc_sc;   /* Supercapacitor State of Charge   [-] */
    float temp_bat; /* Battery temperature              [degC] */
} storage_state_t;

typedef struct {
    float i_bat;    /* Battery current          [A] */
    float i_sc;     /* Supercapacitor current   [A] */
    float p_loss;   /* Power losses             [W] */
} storage_diagnostics_t;

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Map DC-link power to storage-side terminal power across the converter.
 *
 * @param  p  DC-link power [W] (positive = discharge, negative = charge).
 * @return    Storage terminal power [W] (converter loss is return - p >= 0).
 */
static inline float converter_power(float p)
{
    return (p >= 0.0f) ? (p * INV_ETA) : (p * ETA);
}

/**
 * @brief  Solve Thevenin branch current for P_term = (V_oc - R*I)*I.
 *
 * Uses the rationalized root 2*P_term / (V_oc + sqrt(disc)) to
 * avoid float32 cancellation at low power.
 *
 * @param  p_term    Storage terminal power [W] (positive = discharge).
 * @param  v_oc      Open-circuit voltage [V] (> 0).
 * @param  v_oc_sqr  Precomputed v_oc^2 [V^2].
 * @param  four_r    Precomputed 4 * R [Ohm].
 * @param  i_out     Receives branch current [A] if feasible (unchanged on false).
 * @return           true if feasible (discriminant >= 0), false on voltage collapse.
 */
static inline bool thevenin_current(float p_term, float v_oc, float v_oc_sqr, float four_r, float *i_out)
{
    const float discriminant = v_oc_sqr - four_r * p_term;

    if (discriminant < 0.0f) {
        return false;
    } else {
        *i_out = 2.0f * p_term / (v_oc + sqrtf(discriminant));
        return true;
    }
}

/**
 * @brief  Supercapacitor bank voltage calculation.
 *
 * @param  soc_sc   Supercapacitor State of Charge [-].
 * @return          Supercapacitor open-circuit voltage [V], floored at V_SC_FLOOR.
 */
static inline float sc_voltage(float soc_sc)
{
    return fast_maxf(V_SC_MAX * sqrtf(fast_maxf(soc_sc, 0.0f)), V_SC_FLOOR);
}

/**
 * @brief  Advance battery and supercapacitor states by one 1 s discrete step.
 *
 * @param  s      In/out HESS state; left unchanged if either branch is infeasible.
 * @param  p_req  Total DC-link load demand [W] (positive = discharge).
 * @param  p_bat  Commanded battery DC-link power [W] (positive = discharge).
 * @param  t_env  Ambient temperature [degC].
 * @param  d      Optional diagnostic outputs (currents and total loss), or NULL.
 * @return        true if both branches are electrically feasible, false otherwise.
 */
bool plant_step(storage_state_t *s, float p_req, float p_bat, float t_env, storage_diagnostics_t *d);

#endif /* MODEL_H */

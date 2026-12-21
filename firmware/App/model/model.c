/**
 * @file   model.c
 * @brief  Advance battery and supercapacitor states by one 1 s discrete step.
 */

#include "model.h"
#include "ocv.h"
#include <stddef.h>

/* ---- Public functions ---------------------------------------------------- */

bool plant_step(storage_state_t *s, float p_req, float p_bat, float t_env, storage_diagnostics_t *d)
{

    const float v_bat = ocv_pack(s->soc_bat);
    const float v_sc  = sc_voltage(s->soc_sc);

    const float p_term_bat  = converter_power(p_bat);
    float i_bat             = 0.0f;

    /* Validate both branches before mutating *s so infeasible steps fail atomically. */
    if (!thevenin_current(p_term_bat, v_bat, v_bat*v_bat, FOUR_R_BAT, &i_bat)) {
        return false;
    }

    const float p_sc        = p_req - p_bat;
    const float p_term_sc   = converter_power(p_sc);
    float i_sc              = 0.0f;

    if (!thevenin_current(p_term_sc, v_sc, v_sc*v_sc, FOUR_R_SC, &i_sc)) {
        return false;
    }

    const float p_ohm_bat   = i_bat * i_bat * R_BAT;
    const float p_ohm_sc    = i_sc * i_sc * R_SC;

    /* Uses floored v_sc to match MATLAB storage_physics.sc_step(..., energy_floor=true). */
    const float e_sc    = 0.5f * C_SC * v_sc * v_sc;

    s->soc_bat  -= i_bat * INV_Q_BAT;
    s->soc_sc   = fast_clampf((e_sc - v_sc * i_sc) * INV_E_SC, 0.0f, 1.0f);
    s->temp_bat += (p_ohm_bat - H_A * (s->temp_bat - t_env)) * INV_C_TH;

    if (d != NULL) {
        d->i_bat    = i_bat;
        d->i_sc     = i_sc;
        /* Total loss = ohmic heating + bidirectional converter losses (p_term - p_dc >= 0). */
        d->p_loss   = p_ohm_bat + p_ohm_sc + (p_term_bat - p_bat) + (p_term_sc - p_sc);
    }

    return true;
}

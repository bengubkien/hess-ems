/**
 * @file   pmp.c
 * @brief  Pontryagin Minimum Principle optimizer.
 */
#include "pmp.h"
#include "fast_math.h"
#include "model.h"
#include "ocv.h"
#include "params.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* ---- Private constants --------------------------------------------------- */

#define IDX_NEAR_ZERO  33 /* u_candidate[33] = -500 W, safe default on bad input */
#define W_LOSS_KW      (W_LOSS * INV_1000)
#define W_HI_SCALED    (W_HI * INV_BAR_W * INV_BAR_W)
#define W_LO_SCALED    (W_LO * INV_BAR_W * INV_BAR_W)
#define W_T_BAR_SCALED (W_TBAR * INV_T_W * INV_T_W)
#define INV_C_RATE_3   (INV_C_RATE * INV_C_RATE * INV_C_RATE)

/* ---- Private types ------------------------------------------------------- */

/* Loop-invariant state, voltage, thermal, and wear terms precomputed once per step. */
typedef struct {
    float soc_sc;       /* Current supercapacitor SoC [-]                               */
    float temp_bat;     /* Current battery temperature [degC]                           */
    float p_req;        /* Total DC-link load demand [W] (+ = discharge)                */
    float lambda_sc;    /* Co-state estimate lambda_sc [-]                              */
    float v_bat;        /* Battery pack open-circuit voltage [V]                        */
    float v_bat_sqr;    /* Precomputed v_bat^2 [V^2]                                    */
    float v_sc;         /* Supercapacitor open-circuit voltage [V]                      */
    float v_sc_sqr;     /* Precomputed v_sc^2 [V^2]                                     */
    float bat_heat_out; /* Convective heat rejection h_A * (T_bat - T_env) [W]          */
    float wear_coeff;   /* Precomputed w_deg * exp(beta*(T - T_ref)) * (1/Q_Ah)^3       */
} step_ctx_t;

/* ---- Private functions --------------------------------------------------- */

/* Return true only if all six runtime inputs are finite (rejects NaN and +/-Inf). */
static bool inputs_finite(const pmp_in_t *in)
{
    return isfinite(in->f) && isfinite(in->p_req) && isfinite(in->soc_bat) &&
           isfinite(in->soc_sc) && isfinite(in->t_env) && isfinite(in->temp_bat);
}

/* Evaluate Hamiltonian of candidate j, or INFINITY if infeasible. */
static float eval_candidate(const step_ctx_t *c, int32_t j)
{
    /* Battery branch. */
    const float p_bat   = u_candidate[j];
    const float p_t_bat = converter_power(p_bat);
    float i_bat         = 0.0f;

    if (!thevenin_current(p_t_bat, c->v_bat, c->v_bat_sqr, FOUR_R_BAT, &i_bat)) {
        return INFINITY;
    }

    const float i_bat_sqr  = i_bat * i_bat;
    const float p_ohm_bat  = i_bat_sqr * R_BAT;
    const float t_bat_next = c->temp_bat + (p_ohm_bat - c->bat_heat_out) * INV_C_TH;

    /* Supercapacitor branch. */
    const float p_sc   = c->p_req - p_bat;
    const float p_t_sc = converter_power(p_sc);
    float i_sc         = 0.0f;

    if (!thevenin_current(p_t_sc, c->v_sc, c->v_sc_sqr, FOUR_R_SC, &i_sc)) {
        return INFINITY;
    }

    const float p_ohm_sc     = i_sc * i_sc * R_SC;
    const float delta_soc_sc = -(c->v_sc * i_sc) * INV_E_SC;
    const float soc_sc_next  = c->soc_sc + delta_soc_sc;

    if (soc_sc_next < SC_MIN || soc_sc_next > SC_MAX) {
        return INFINITY;
    }

    /* Running cost L(x, u): losses, cubic C-rate wear, SoC/thermal barriers, SC tracking. */
    const float l_loss = (p_ohm_bat + p_ohm_sc + (p_t_bat - p_bat) + (p_t_sc - p_sc)) * W_LOSS_KW;

    /* Reuse i_bat_sqr so |I_bat|^3 needs only one extra multiply. */
    const float l_deg = c->wear_coeff * (i_bat_sqr * fabsf(i_bat));

    /* Soft quadratic barriers on SC SoC (upper and lower bounds are mutually exclusive). */
    float l_sc_bar = 0.0f;
    if (soc_sc_next > BAR_HI) {
        const float soc_overshoot = soc_sc_next - BAR_HI;
        l_sc_bar                  = W_HI_SCALED * soc_overshoot * soc_overshoot;
    } else if (soc_sc_next < BAR_LO) {
        const float soc_undershoot = BAR_LO - soc_sc_next;
        l_sc_bar                   = W_LO_SCALED * soc_undershoot * soc_undershoot;
    }

    /* Soft quadratic thermal ceiling barrier above T_CEIL. */
    float l_t_bar = 0.0f;
    if (t_bat_next > T_CEIL) {
        const float t_bat_overshoot = t_bat_next - T_CEIL;
        l_t_bar                     = W_T_BAR_SCALED * t_bat_overshoot * t_bat_overshoot;
    }

    /* Quadratic SC SoC tracking penalty around SOC_REF. */
    const float e_soc_sc     = soc_sc_next - SOC_REF;
    const float l_sc_soc_ref = W_SC * e_soc_sc * e_soc_sc;

    /* Hamiltonian H = L(x, u) + lambda_sc * delta_soc_sc. */
    return l_loss + l_sc_soc_ref + l_deg + l_sc_bar + l_t_bar + c->lambda_sc * delta_soc_sc;
}

/* Return the grid index whose power is closest to p_req in O(1) (ties go to lower index). */
static int32_t fallback_nearest(float p_req)
{
    const float t = fast_clampf((p_req - U_MIN) * INV_U_STEP, 0.0f, (float)(N_CAND - 1));
    int32_t j     = (int32_t)t;

    if (j + 1 < N_CAND && fabsf(u_candidate[j + 1] - p_req) < fabsf(u_candidate[j] - p_req)) {
        j++;
    }
    return j;
}

/*
 * Analytically invert battery/SC Thevenin limits and SC SoC bounds [SC_MIN, SC_MAX]
 * into the contiguous feasible candidate index range [lo_out, hi_out] in O(1).
 * A +/-1 index guard + edge trim guarantees exact agreement with eval_candidate().
 */
static bool feasible_bounds(const step_ctx_t *c, int32_t *lo_out, int32_t *hi_out)
{
    /* Battery max DC-link discharge power before voltage collapse: eta * V_bat^2 / (4*R_bat). */
    const float p_bat_max = converter_dc_power(c->v_bat_sqr * (0.5f * INV_2R_BAT));

    /* Invert delta_soc_sc = -(v_sc * i_sc) / E_SC_MAX and clamp discharge to Thevenin peak. */
    const float inv_v_sc = 1.0f / c->v_sc;
    const float i_sc_lo  = (c->soc_sc - SC_MAX) * E_SC_MAX * inv_v_sc;
    const float i_sc_hi  = fast_minf((c->soc_sc - SC_MIN) * E_SC_MAX * inv_v_sc,
                                     c->v_sc * INV_2R_SC);
    if (i_sc_lo > i_sc_hi) {
        return false;
    }

    /* Map feasible SC current interval -> SC DC-link power -> battery DC-link power. */
    const float p_sc_lo  = converter_dc_power(thevenin_power(i_sc_lo, c->v_sc, R_SC));
    const float p_sc_hi  = converter_dc_power(thevenin_power(i_sc_hi, c->v_sc, R_SC));
    const float p_bat_lo = c->p_req - p_sc_hi;
    const float p_bat_hi = fast_minf(p_bat_max, c->p_req - p_sc_lo);

    if (p_bat_lo > p_bat_hi || p_bat_lo > u_candidate[N_CAND - 1] + U_STEP ||
        p_bat_hi < u_candidate[0] - U_STEP) {
        return false;
    }

    /* Map to grid indices with +/-1 rounding guard, then trim any infeasible endpoints. */
    int32_t lo = (int32_t)fast_clampf((p_bat_lo - U_MIN) * INV_U_STEP, 0.0f,
                                      (float)(N_CAND - 1)) - 1;
    int32_t hi = (int32_t)fast_clampf((p_bat_hi - U_MIN) * INV_U_STEP, 0.0f,
                                      (float)(N_CAND - 1)) + 1;
    if (lo < 0) {
        lo = 0;
    }
    if (hi >= N_CAND) {
        hi = N_CAND - 1;
    }

    while (lo <= hi && !isfinite(eval_candidate(c, lo))) {
        lo++;
    }
    while (lo <= hi && !isfinite(eval_candidate(c, hi))) {
        hi--;
    }
    if (lo > hi) {
        return false;
    }

    *lo_out = lo;
    *hi_out = hi;
    return true;
}

/*
 * Discrete binary slope search over a unimodal feasible interval [lo, hi].
 * Evaluates O(log N) (~11) candidates instead of 101; '<=' keeps the first tie.
 */
static int32_t search_unimodal(const step_ctx_t *c, int32_t lo, int32_t hi)
{
    while (lo < hi) {
        const int32_t mid = lo + (hi - lo) / 2;
        if (eval_candidate(c, mid) <= eval_candidate(c, mid + 1)) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    return lo;
}

/* ---- Public functions ---------------------------------------------------- */

pmp_status_t pmp_step(const pmp_in_t *in, const costate_estimator_t *est, pmp_out_t *out, float *h)
{
    /* Reject NULL pointers before dereferencing any argument. */
    if (in == NULL || est == NULL || est->eval == NULL || out == NULL) {
        return PMP_ERR_BAD_INPUT;
    }

    /* Guard against NaN / +/-Inf inputs with a safe near-zero battery command. */
    if (!inputs_finite(in)) {
        if (h != NULL) {
            for (int32_t i = 0; i < N_CAND; i++) {
                h[i] = INFINITY;
            }
        }

        *out = (pmp_out_t){
            .p_bat     = u_candidate[IDX_NEAR_ZERO],
            .lambda_sc = 0.0f,
            .idx       = IDX_NEAR_ZERO,
            .status    = PMP_ERR_BAD_INPUT,
        };
        return PMP_ERR_BAD_INPUT;
    }

    /* Clamp inputs to the co-state estimator's trained box [in_lo, in_hi]. */
    float in_clamped[4] = {in->soc_bat, in->soc_sc, in->temp_bat, in->f};
    for (int d = 0; d < 4; d++) {
        in_clamped[d] = fast_clampf(in_clamped[d], in_lo[d], in_hi[d]);
    }

    /* Query co-state and precompute loop-invariant physics/cost terms once. */
    const float lambda_sc = est->eval(in_clamped, est->ctx);
    const float v_bat     = ocv_pack(in->soc_bat);
    const float v_sc      = sc_voltage(in->soc_sc);

    const step_ctx_t ctx = {
        .soc_sc       = in->soc_sc,
        .temp_bat     = in->temp_bat,
        .p_req        = in->p_req,
        .lambda_sc    = lambda_sc,
        .v_bat        = v_bat,
        .v_bat_sqr    = v_bat * v_bat,
        .v_sc         = v_sc,
        .v_sc_sqr     = v_sc * v_sc,
        .bat_heat_out = H_A * (in->temp_bat - in->t_env),
        .wear_coeff   = W_DEG * fast_expf(BETA_T * (in->temp_bat - T_WEAR_REF)) * INV_C_RATE_3,
    };

    pmp_status_t status = PMP_OK;
    int32_t idx         = -1;

    if (h != NULL) {
        /* Diagnostic path: evaluate every candidate to populate h[0..N_CAND-1]. */
        float best = INFINITY;
        for (int32_t j = 0; j < N_CAND; j++) {
            const float hamiltonian = eval_candidate(&ctx, j);
            h[j]                    = hamiltonian;
            if (hamiltonian < best) {
                best = hamiltonian;
                idx  = j;
            }
        }
        if (idx < 0) {
            status = PMP_FALLBACK;
            idx    = fallback_nearest(in->p_req);
        }
    } else {
        /* Fast real-time path: O(1) feasible range + O(log N) unimodal search. */
        int32_t lo = 0;
        int32_t hi = N_CAND - 1;
        if (feasible_bounds(&ctx, &lo, &hi)) {
            idx = search_unimodal(&ctx, lo, hi);
        } else {
            status = PMP_FALLBACK;
            idx    = fallback_nearest(in->p_req);
        }
    }

    *out = (pmp_out_t){
        .p_bat     = u_candidate[idx],
        .lambda_sc = lambda_sc,
        .idx       = idx,
        .status    = status,
    };
    return status;
}

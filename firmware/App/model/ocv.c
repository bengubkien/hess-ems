/**
 * @file   ocv.c
 * @brief  Piecewise-cubic LFP open-circuit voltage lookup via binary search.
 */

#include "ocv.h"
#include "fast_math.h"
#include "params.h"

/* ---- Public functions ---------------------------------------------------- */

float ocv_cell(float soc)
{
    const float s = fast_clampf(soc, ocv_soc[0], ocv_soc[OCV_N_SOC - 1]);
    int lo        = 0;
    int hi        = OCV_N_SOC - 2; /* 12 SoC nodes define 11 segments: 0..10 */

    /* Invariant: target segment is in [lo, hi] and ocv_soc[lo] <= s. */
    while (lo < hi) {
        /* Bias mid upward so lo = mid always shrinks [lo, hi] when hi == lo + 1. */
        const int mid = lo + (hi - lo + 1) / 2;
        if (s >= ocv_soc[mid]) {
            lo = mid;
        } else {
            hi = mid - 1;
        }
    }

    const float dx       = s - ocv_soc[lo];
    const float *const k = ocv_coef[lo];

    /* Horner evaluation of a*dx^3 + b*dx^2 + c*dx + d. */
    return ((k[0] * dx + k[1]) * dx + k[2]) * dx + k[3];
}

float ocv_pack(float soc)
{
    return N_SERIES * ocv_cell(soc);
}

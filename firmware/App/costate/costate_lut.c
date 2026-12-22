/**
 * @file   costate_lut.c
 * @brief  4D multilinear interpolation over the 16-bit co-state look-up table.
 */
#include "costate_lut.h"
#include "lut_data.h"
#include <stdint.h>

/* ---- Private constants --------------------------------------------------- */

/* MATLAB column-major strides: axis 0 (SoC_bat) varies fastest in lut_q[]. */
enum {
    S0 = 1,
    S1 = LUT_N1,
    S2 = LUT_N1 * LUT_N2,
    S3 = LUT_N1 * LUT_N2 * LUT_N3,
};

static const int32_t lut_n[4]      = {LUT_N1, LUT_N2, LUT_N3, LUT_N4};
static const int32_t lut_stride[4] = {S0, S1, S2, S3};

/*
 * Offsets of the 8 axis-0 pairs (16 cell corners) relative to the cell's base
 * index. Because S0 == 1, the upper axis-0 corner is always adjacent at p[1].
 */
static const int32_t face_off[8] = {
    0,  S1,      S2,      S2 + S1,
    S3, S3 + S1, S3 + S2, S3 + S2 + S1,
};

/* ---- Public functions ---------------------------------------------------- */

float costate_lut_eval(const float q[4], void *ctx)
{
    (void)ctx; /* Stateless Flash table; context unused. */

    float w[4];
    int32_t base = 0;

    /* Locate the lower cell index and fractional weight [0, 1] on each axis. */
    for (int d = 0; d < 4; d++) {
        const float t       = (q[d] - lut_lo[d]) * lut_inv_step[d];
        const int32_t max_i = lut_n[d] - 2;
        int32_t idx;

        /* Guard bounds before casting to int32_t (avoids floorf and UB overflow). */
        if (t <= 0.0f) {
            idx = 0;
        } else if (t >= (float)max_i) {
            idx = max_i;
        } else {
            idx = (int32_t)t;
        }

        w[d]  = t - (float)idx;
        base += idx * lut_stride[d];
    }

    /* Fold 16 corners -> 8 by interpolating contiguous axis-0 pairs on load. */
    float v[8];
    for (int k = 0; k < 8; k++) {
        const int16_t *const p = &lut_q[base + face_off[k]];
        const float a          = (float)p[0];
        const float b          = (float)p[1];
        v[k]                   = a + w[0] * (b - a);
    }

    /* Collapse the remaining three axes in-place: 8 -> 4 -> 2 -> 1. */
    for (int k = 0; k < 4; k++) {
        v[k] = v[2 * k] + w[1] * (v[2 * k + 1] - v[2 * k]);
    }
    for (int k = 0; k < 2; k++) {
        v[k] = v[2 * k] + w[2] * (v[2 * k + 1] - v[2 * k]);
    }
    const float q_val = v[0] + w[3] * (v[1] - v[0]);

    /* Dequantize int16 grid value back to physical co-state scale. */
    return LUT_SCALE * q_val + LUT_OFFSET;
}

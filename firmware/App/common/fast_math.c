/**
 * @file   fast_math.c
 * @brief  Implementation of fast single-precision math helpers.
 */
#include "fast_math.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* ---- Private constants --------------------------------------------------- */

#define INV_LN2 1.44269502f
#define LN2_HI  0.693145752f
#define LN2_LO  1.42860677e-6f

#define EXP_C2  0.5f
#define EXP_C3  0.166665986f
#define EXP_C4  0.0416665040f
#define EXP_C5  0.00835985783f
#define EXP_C6  0.00139295438f

#define EXP_HI  88.0f
#define EXP_LO  (-87.0f)
#define TANH_SAT 9.0f
#define SINH_SMALL 0.5f

#define SINH_C3 (1.0f / 6.0f)
#define SINH_C5 (1.0f / 120.0f)
#define SINH_C7 (1.0f / 5040.0f)

/* ---- Public functions ---------------------------------------------------- */

float fast_expf(float x)
{
    /* High and low guards. */
    if (x != x) {
        return x;
    }
    if (x >= EXP_HI) {
        return INFINITY;
    }
    if (x <= EXP_LO) {
        return 0.0f;
    }

    /* Exponential approximation e^x ~= 2^k * e^r, first compute e^r with Horner polynomial. */
    const float z   = x * INV_LN2;
    const int32_t k = (int32_t)(z + ((z >= 0.0f) ? 0.5f : -0.5f));
    const float k_f = (float)k;
    const float r   = (x - k_f * LN2_HI) - k_f * LN2_LO;

    const float e_r = 1.0f + r + (r*r) * (EXP_C2 + r * (EXP_C3 + r * (EXP_C4 + r * (EXP_C5 + r * EXP_C6))));

    /* Compute 2^k via IEEE-754 exponent bits. */
    const uint32_t bits = (uint32_t)(k + 127) << 23u;
    float scale;
    memcpy(&scale, &bits, sizeof scale);

    /* Return e^x approximation. */
    return e_r * scale;
}

float fast_tanhf(float x)
{
    /* NaN guard. */
    if (x != x) {return x;}

    const float abs_x = fabsf(x);

    /* For |x| >= 9, tanh(|x|) rounds to 1.0f in float32; skip exp and divide. */
    if (abs_x >= TANH_SAT) {
        return (x < 0.0f) ? -1.0f : 1.0f;
    }

    /* tanh(|x|) = (1 - e^(-2|x|)) / (1 + e^(-2|x|)); non-positive exponent prevents overflow. */
    const float e   = fast_expf(-2.0f * abs_x);
    const float mag = (1.0f - e) / (1.0f + e);

    /* Restore sign and return. */
    return (x < 0.0f) ? -mag : mag;
}

float fast_sinhf(float x)
{
    /* NaN guard. */
    if (x != x) {return x;}

    const float abs_x = fabsf(x);

    /* Near 0, e^x - e^-x cancels leading digits; use odd Taylor series instead. */
    if (abs_x < SINH_SMALL) {
        const float x_sqr = x * x;
        return x * (1.0f + x_sqr * (SINH_C3 + x_sqr * (SINH_C5 + x_sqr * SINH_C7)));
    }

    /* Guard overflow before fast_expf (e^88 approaches FLT_MAX). */
    if (abs_x >= EXP_HI) {return (x < 0.0f) ? -INFINITY : INFINITY;}

    /* sinh(|x|) = (e^|x| - e^-|x|) / 2; reuse 1/e to avoid a second exp call. */
    const float e = fast_expf(abs_x);
    const float mag = 0.5f * (e - 1.0f/e);

    /* Restore sign and return. */
    return (x < 0.0f) ? -mag : mag;
}

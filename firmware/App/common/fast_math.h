/**
 * @file   fast_math.h
 * @brief  Single-precision math primitives and fast IEEE-754 transcendentals.
 *
 * Pure C11, zero dynamic allocation, no hardware/HAL dependencies.
 */
#ifndef FAST_MATH_H
#define FAST_MATH_H

/* ---- Public API ---------------------------------------------------------- */

/** @brief Return minimum value between [a, b]. */
static inline float fast_minf(float a, float b)
{
    return (a < b) ? a : b;
}

/** @brief Return maximum value between [a, b]. */
static inline float fast_maxf(float a, float b)
{
    return (a > b) ? a : b;
}

/** @brief Clamp x to [lo, hi] (requires lo <= hi). */
static inline float fast_clampf(float x, float lo, float hi)
{
    return fast_minf(fast_maxf(x, lo), hi);
}

/**
 * @brief  Fast single-precision exponential approximation.
 *
 * @param  x  Exponent input (finite; saturates cleanly outside [-87.0f, 88.0f]).
 * @return    Approximate exp(x), max relative error <= 2e-7 on [-87, 88].
 */
float fast_expf(float x);

/**
 * @brief  Fast single-precision hyperbolic tangent approximation.
 *
 * @param  x  Hyperbolic tangent input (finite; saturates cleanly to +/-1 for |x| >= 9).
 * @return    Approximate tanh(x), max absolute error <= 2e-7 for all finite x.
 */
float fast_tanhf(float x);

/**
 * @brief  Fast single-precision hyperbolic sine approximation.
 *
 * @param  x  Hyperbolic sine input (finite; saturates cleanly outside [-88, 88]).
 * @return    Approximate sinh(x), max relative error <= 3e-7 on [-10, 10].
 */
float fast_sinhf(float x);

#endif /* FAST_MATH_H */

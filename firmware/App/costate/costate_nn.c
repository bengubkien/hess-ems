/**
 * @file   costate_nn.c
 * @brief  4->64->64->64->1 MLP co-state estimator.
 */
#include "costate_nn.h"
#include "fast_math.h"
#include "nn_data.h"

/* ---- Private functions --------------------------------------------------- */

_Static_assert((NN_N_IN % 4) == 0, "dot_4_way requires NN_N_IN to be a multiple of 4");
_Static_assert((NN_N_HID % 4) == 0, "dot_4_way requires NN_N_HID to be a multiple of 4");
static float dot_4_way(const float *w, const float *x, int n)
{
    float a0 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
    float a3 = 0.0f;

    /* Four independent accumulators break the FPU pipeline dependency chain. */
    for (int i = 0; i < n; i += 4) {
        a0 += w[i + 0] * x[i + 0];
        a1 += w[i + 1] * x[i + 1];
        a2 += w[i + 2] * x[i + 2];
        a3 += w[i + 3] * x[i + 3];
    }

    return (a0 + a1) + (a2 + a3);
}
/* Hidden layer: out = tanh(W * x + b), with W stored [output][input]. */
static void dense_tanh(const float *w, const float *b, const float *x, int n_in, float *out)
{
    for (int o = 0; o < NN_N_HID; o++) {
        out[o] = fast_tanhf(dot_4_way(&w[o * n_in], x, n_in) + b[o]);
    }
}

/* ---- Public functions ---------------------------------------------------- */

/* Stateless network weights; context unused. */
float costate_nn_eval(const float q[4], void *ctx)
{
    (void)ctx;

    float z[NN_N_IN];
    float buffer_a[NN_N_HID];
    float buffer_b[NN_N_HID];

    for (int i = 0; i < NN_N_IN; i++) {
        /* Standardize inputs using training mean and inverse std-dev. */
        z[i] = (q[i] - nn_mu[i]) * nn_inv_sigma[i];
    }

    /* Ping-pong two 64-float buffers across 3 hidden layers (saves 256 B stack). */
    dense_tanh(&nn_w1[0][0], nn_b1, z, NN_N_IN, buffer_a);
    dense_tanh(&nn_w2[0][0], nn_b2, buffer_a, NN_N_HID, buffer_b);
    dense_tanh(&nn_w3[0][0], nn_b3, buffer_b, NN_N_HID, buffer_a);

    /* Linear output head, undo asinh target compression, and clamp to labelled range. */
    const float y       = dot_4_way(nn_w4, buffer_a, NN_N_HID) + NN_B4;
    const float lambda  = NN_T_SCALE * fast_sinhf(y * NN_T_SIGMA + NN_T_MU);

    return fast_clampf(lambda, NN_T_LO, NN_T_HI);
}

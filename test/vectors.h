/**
 * @file   vectors.h
 * @brief  Binary record layouts matching test/data/ MATLAB reference vectors.
 */
#ifndef VECTORS_H
#define VECTORS_H

#include "params.h"
#include <stdint.h>

typedef struct {
    float soc;
    float v; /* cell voltage [V] */
} ocv_vec_t;

typedef struct {
    float q[4]; /* SoC_bat, SoC_SC, T [degC], f [kW] */
    float lambda;
} costate_vec_t;

enum {
    VEC_US06   = 0,
    VEC_LA92   = 1,
    VEC_RANDOM = 2,
    VEC_EDGE   = 3,
};

typedef struct {
    float in[6]; /* soc_bat, soc_sc, temp_c, t_env_c, p_req_w, f_kw */
    int32_t kind;
    int32_t idx;
    int32_t fallback;
    float lambda;
    float p_bat_w;
    float h[N_CAND];
} step_vec_t;

#endif /* VECTORS_H */

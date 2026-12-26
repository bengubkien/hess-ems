/**
 * @file   test_closed_loop.c
 * @brief  Pure-C closed-loop DA-PMP verification on US06 and LA92 drive cycles.
 */
#include "costate_lut.h"
#include "costate_nn.h"
#include "fast_math.h"
#include "model.h"
#include "params.h"
#include "pmp.h"
#include "unity.h"
#include "vec_io.h"
#include "vectors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

void setUp(void) {}
void tearDown(void) {}

/* Mirror objective_cost.evaluate() for one 1 s step (wear uses temp_old; barriers use s). */
static float step_running_cost(float temp_old, const storage_state_t *s,
                               const storage_diagnostics_t *d)
{
    const float l_loss = W_LOSS * d->p_loss * INV_1000;

    const float c_rate = fabsf(d->i_bat) * INV_C_RATE;
    const float l_deg  = W_DEG * fast_expf(BETA_T * (temp_old - T_WEAR_REF)) *
                        (c_rate * c_rate * c_rate);

    const float e_sc_ref = s->soc_sc - SOC_REF;
    const float l_sc_ref = W_SC * e_sc_ref * e_sc_ref;

    float l_sc_bar = 0.0f;
    if (s->soc_sc > BAR_HI) {
        const float overshoot = (s->soc_sc - BAR_HI) * INV_BAR_W;
        l_sc_bar              = W_HI * overshoot * overshoot;
    } else if (s->soc_sc < BAR_LO) {
        const float undershoot = (BAR_LO - s->soc_sc) * INV_BAR_W;
        l_sc_bar               = W_LO * undershoot * undershoot;
    }

    float l_t_bar = 0.0f;
    if (s->temp_bat > T_CEIL) {
        const float overshoot = (s->temp_bat - T_CEIL) * INV_T_W;
        l_t_bar               = W_TBAR * overshoot * overshoot;
    }

    return l_loss + l_deg + l_sc_ref + l_sc_bar + l_t_bar;
}

static void run_cycle(const char *label, const char *path, int32_t kind,
                      const costate_estimator_t *est, float ref_j_k, float ref_soc_end)
{
    step_vec_t *vec = NULL;
    const size_t n  = vec_load(path, sizeof(step_vec_t), (void **)&vec);

    storage_state_t s = {0};
    size_t steps      = 0;
    size_t exact      = 0;
    float max_dx      = 0.0f;
    float j_run       = 0.0f;

    for (size_t i = 0; i < n; i++) {
        if (vec[i].kind != kind) {
            continue;
        }
        if (steps == 0u) {
            s = (storage_state_t){
                .soc_bat  = vec[i].in[0],
                .soc_sc   = vec[i].in[1],
                .temp_bat = vec[i].in[2],
            };
        }

        /* Measure closed-loop drift against MATLAB double-precision trajectory. */
        max_dx = fast_maxf(max_dx, fabsf(s.soc_bat - vec[i].in[0]));
        max_dx = fast_maxf(max_dx, fabsf(s.soc_sc - vec[i].in[1]));
        max_dx = fast_maxf(max_dx, fabsf(s.temp_bat - vec[i].in[2]));

        const pmp_in_t in = {
            .soc_bat  = s.soc_bat,
            .soc_sc   = s.soc_sc,
            .temp_bat = s.temp_bat,
            .t_env    = vec[i].in[3],
            .p_req    = vec[i].in[4],
            .f        = vec[i].in[5],
        };
        pmp_out_t out;
        const pmp_status_t status = pmp_step(&in, est, &out, NULL);

        TEST_ASSERT_EQUAL_INT(PMP_OK, status);
        if (out.idx == vec[i].idx) {
            exact++;
        }

        const float temp_old = s.temp_bat;
        storage_diagnostics_t diag;
        TEST_ASSERT_TRUE(plant_step(&s, in.p_req, out.p_bat, in.t_env, &diag));

        j_run += step_running_cost(temp_old, &s, &diag);
        steps++;
    }

    free(vec);

    const float j_k = j_run * INV_1000;
    printf("  %-9s: %4zu steps, %4zu exact (%.2f%%), max dx %.2e, "
           "J_run %.4f (ref %.4f), SoC_sc %.4f (ref %.4f)\n",
           label, steps, exact, 100.0 * (double)exact / (double)steps, (double)max_dx, (double)j_k,
           (double)ref_j_k, (double)s.soc_sc, (double)ref_soc_end);

    TEST_ASSERT_TRUE_MESSAGE(steps > 0u, "No trajectory records found for drive cycle");
    TEST_ASSERT_EQUAL_UINT_MESSAGE((unsigned int)steps, (unsigned int)exact,
                                   "Closed-loop decision diverged from MATLAB reference");
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, ref_j_k, j_k);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, ref_soc_end, s.soc_sc);
}

static void test_us06_lut(void)
{
    const costate_estimator_t est = costate_lut_estimator();
    run_cycle("US06 LUT", "data/step_lut.bin", VEC_US06, &est, 10.8233f, 0.3845f);
}

static void test_us06_nn(void)
{
    const costate_estimator_t est = costate_nn_estimator();
    run_cycle("US06 NN", "data/step_nn.bin", VEC_US06, &est, 10.8244f, 0.3830f);
}

static void test_la92_lut(void)
{
    const costate_estimator_t est = costate_lut_estimator();
    run_cycle("LA92 LUT", "data/step_lut.bin", VEC_LA92, &est, 4.7760f, 0.5007f);
}

static void test_la92_nn(void)
{
    const costate_estimator_t est = costate_nn_estimator();
    run_cycle("LA92 NN", "data/step_nn.bin", VEC_LA92, &est, 4.7680f, 0.5015f);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_us06_lut);
    RUN_TEST(test_us06_nn);
    RUN_TEST(test_la92_lut);
    RUN_TEST(test_la92_nn);
    return UNITY_END();
}

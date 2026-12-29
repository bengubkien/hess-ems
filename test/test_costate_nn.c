/**
 * @file   test_costate_nn.c
 * @brief  Unity tests for 4-64-64-64-1 MLP co-state estimator against 3,016 MATLAB vectors.
 */
#include "costate_nn.h"
#include "unity.h"
#include "vec_io.h"
#include "vectors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

void setUp(void) {}
void tearDown(void) {}

static void test_nn_matches_matlab(void)
{
    costate_vec_t *vec            = NULL;
    const size_t n                = vec_load("data/nn.bin", sizeof(costate_vec_t), (void **)&vec);
    const costate_estimator_t est = costate_nn_estimator();

    float peak = 0.0f;
    for (size_t i = 0; i < n; i++) {
        const float mag = fabsf(vec[i].lambda);
        if (mag > peak) {
            peak = mag;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(peak > 0.0f, "Peak co-state in nn.bin is zero");

    size_t bad    = 0;
    float max_rel = 0.0f;

    for (size_t i = 0; i < n; i++) {
        const float got = est.eval(vec[i].q, est.ctx);
        const float ref = vec[i].lambda;
        const float rel = fabsf(got - ref) / peak;

        if (rel > max_rel) {
            max_rel = rel;
        }
        /* 1e-5 relative to peak accounts for fast_tanhf/fast_sinhf approximation error. */
        if (!(rel <= 1e-5f)) {
            bad++;
        }
    }

    printf("  nn:  %zu records, max |error|/peak = %.3e (tol 1e-5)\n", n, (double)max_rel);
    free(vec);

    TEST_ASSERT_EQUAL_UINT_MESSAGE(0u, (unsigned int)bad, "NN exceeded 1e-5 relative tolerance");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_nn_matches_matlab);
    return UNITY_END();
}

/**
 * @file   test_costate_lut.c
 * @brief  Unity tests for 4D multilinear LUT against 6,916 MATLAB vectors.
 */
#include "costate_lut.h"
#include "unity.h"
#include "vec_io.h"
#include "vectors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

void setUp(void) {}
void tearDown(void) {}

static void test_lut_matches_matlab(void)
{
    costate_vec_t *vec = NULL;
    const size_t n     = vec_load("data/lut.bin", sizeof(costate_vec_t), (void **)&vec);
    const costate_estimator_t est = costate_lut_estimator();

    float peak = 0.0f;
    for (size_t i = 0; i < n; i++) {
        const float mag = fabsf(vec[i].lambda);
        if (mag > peak) {
            peak = mag;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(peak > 0.0f, "Peak co-state in lut.bin is zero");

    size_t exact  = 0;
    size_t bad    = 0;
    float max_rel = 0.0f;

    for (size_t i = 0; i < n; i++) {
        const float got = est.eval(vec[i].q, est.ctx);
        const float ref = vec[i].lambda;
        const float rel = fabsf(got - ref) / peak;

        exact += (size_t)vec_bit_equal(got, ref);
        if (rel > max_rel) {
            max_rel = rel;
        }
        if (!(rel <= 1e-6f)) {
            bad++;
        }
    }

    printf("  lut: %zu records, %zu bit-exact, max |error|/peak = %.3g\n", n, exact,
           (double)max_rel);
    free(vec);

    TEST_ASSERT_EQUAL_UINT_MESSAGE(0u, (unsigned int)bad, "LUT exceeded tolerance");
    TEST_ASSERT_EQUAL_UINT_MESSAGE((unsigned int)n, (unsigned int)exact,
                                   "Expected 100% bit-exact LUT parity");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lut_matches_matlab);
    return UNITY_END();
}

/**
 * @file   test_ocv.c
 * @brief  Unity tests for binary-search LFP OCV against 2,013 MATLAB vectors.
 */
#include "ocv.h"
#include "params.h"
#include "unity.h"
#include "vec_io.h"
#include "vectors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

void setUp(void) {}
void tearDown(void) {}

static void test_ocv_matches_matlab(void)
{
    ocv_vec_t *vec = NULL;
    const size_t n = vec_load("data/ocv.bin", sizeof(ocv_vec_t), (void **)&vec);
    size_t exact   = 0;
    size_t bad     = 0;
    float max_err  = 0.0f;

    for (size_t i = 0; i < n; i++) {
        const float got = ocv_cell(vec[i].soc);
        const float ref = vec[i].v;
        const float err = fabsf(got - ref);

        exact += (size_t)vec_bit_equal(got, ref);
        if (err > max_err) {
            max_err = err;
        }
        if (!(err <= 1e-6f * fabsf(ref))) {
            bad++;
        }
    }

    printf("  ocv: %zu records, %zu bit-exact, max |error| = %.3g V\n", n, exact, (double)max_err);
    free(vec);

    TEST_ASSERT_EQUAL_UINT_MESSAGE(0u, (unsigned int)bad, "OCV exceeded tolerance");
    TEST_ASSERT_EQUAL_UINT_MESSAGE((unsigned int)n, (unsigned int)exact,
                                   "Expected 100% bit-exact OCV parity");
}

static void test_ocv_pack_and_clamping(void)
{
    TEST_ASSERT_EQUAL_FLOAT(ocv_cell(0.0f), ocv_cell(-0.5f));
    TEST_ASSERT_EQUAL_FLOAT(ocv_cell(1.0f), ocv_cell(1.5f));
    TEST_ASSERT_EQUAL_FLOAT(N_SERIES * ocv_cell(0.5f), ocv_pack(0.5f));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ocv_matches_matlab);
    RUN_TEST(test_ocv_pack_and_clamping);
    return UNITY_END();
}

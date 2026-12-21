/**
 * @file   test_fast_math.c
 * @brief  Unity tests for fast_math against libm and boundary edge cases.
 */
#include "fast_math.h"
#include "unity.h"
#include <math.h>
#include <stdio.h>

void setUp(void) {}
void tearDown(void) {}

static void test_min_max_clamp(void)
{
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, fast_minf(-3.0f, 2.0f));
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, fast_minf(2.0f, -3.0f));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, fast_minf(5.0f, 5.0f));

    TEST_ASSERT_EQUAL_FLOAT(2.0f, fast_maxf(-3.0f, 2.0f));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, fast_maxf(2.0f, -3.0f));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, fast_maxf(5.0f, 5.0f));

    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_clampf(-5.0f, 0.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(4.5f, fast_clampf(4.5f, 0.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, fast_clampf(25.0f, 0.0f, 10.0f));
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, fast_clampf(-10.0f, -2.0f, -1.0f));
}

static void test_fast_expf(void)
{
    const int n_pts = 2001;
    const float lo  = -86.5f;
    const float hi  = 87.5f;
    float max_rel   = 0.0f;

    for (int i = 0; i < n_pts; i++) {
        const float x   = lo + (hi - lo) * ((float)i / (float)(n_pts - 1));
        const float got = fast_expf(x);
        const float ref = expf(x);
        const float rel = fabsf(got - ref) / ref;

        if (rel > max_rel) {
            max_rel = rel;
        }
        TEST_ASSERT_TRUE_MESSAGE(rel <= 2e-7f, "fast_expf exceeded 2e-7 relative error");
    }
    printf("  fast_expf  [-86.5, 87.5]: max rel err = %.3e\n", (double)max_rel);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, fast_expf(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_expf(-87.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_expf(-1000.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_expf(-INFINITY));
    TEST_ASSERT_TRUE(isinf(fast_expf(88.0f)) && fast_expf(88.0f) > 0.0f);
    TEST_ASSERT_TRUE(isinf(fast_expf(1000.0f)) && fast_expf(1000.0f) > 0.0f);
    TEST_ASSERT_TRUE(isinf(fast_expf(INFINITY)) && fast_expf(INFINITY) > 0.0f);
    TEST_ASSERT_TRUE(isnan(fast_expf(NAN)));
}

static void test_fast_tanhf(void)
{
    const int n_pts = 4001;
    const float lo  = -15.0f;
    const float hi  = 15.0f;
    float max_abs   = 0.0f;

    for (int i = 0; i < n_pts; i++) {
        const float x   = lo + (hi - lo) * ((float)i / (float)(n_pts - 1));
        const float got = fast_tanhf(x);
        const float ref = tanhf(x);
        const float err = fabsf(got - ref);

        if (err > max_abs) {
            max_abs = err;
        }
        TEST_ASSERT_TRUE_MESSAGE(err <= 2e-7f, "fast_tanhf exceeded 2e-7 absolute error");
    }
    printf("  fast_tanhf [-15.0, 15.0]: max abs err = %.3e\n", (double)max_abs);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_tanhf(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, fast_tanhf(9.0f));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, fast_tanhf(-9.0f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, fast_tanhf(100.0f));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, fast_tanhf(-100.0f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, fast_tanhf(INFINITY));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, fast_tanhf(-INFINITY));
    TEST_ASSERT_TRUE(isnan(fast_tanhf(NAN)));
}

static void test_fast_sinhf(void)
{
    const int n_pts = 4001;
    const float lo  = -10.0f;
    const float hi  = 10.0f;
    float max_rel   = 0.0f;

    for (int i = 0; i < n_pts; i++) {
        const float x = lo + (hi - lo) * ((float)i / (float)(n_pts - 1));
        if (x == 0.0f) {
            continue;
        }
        const float got = fast_sinhf(x);
        const float ref = sinhf(x);
        const float rel = fabsf(got - ref) / fabsf(ref);

        if (rel > max_rel) {
            max_rel = rel;
        }
        TEST_ASSERT_TRUE_MESSAGE(rel <= 3e-7f, "fast_sinhf exceeded 3e-7 relative error");
    }

    /* Probe near-zero cancellation region and the |x| = 0.5f Taylor/exp seam. */
    static const float probes[] = {
        -0.501f, -0.5f, -0.499f, -1e-3f, -1e-4f, -1e-5f, -1e-6f,
        1e-6f,   1e-5f, 1e-4f,   1e-3f,  0.499f, 0.5f,   0.501f,
    };
    const size_t n_probes = sizeof(probes) / sizeof(probes[0]);

    for (size_t i = 0; i < n_probes; i++) {
        const float x   = probes[i];
        const float got = fast_sinhf(x);
        const float ref = sinhf(x);
        const float rel = fabsf(got - ref) / fabsf(ref);

        if (rel > max_rel) {
            max_rel = rel;
        }
        TEST_ASSERT_TRUE_MESSAGE(rel <= 3e-7f, "fast_sinhf probe exceeded 3e-7 relative error");
    }
    printf("  fast_sinhf [-10.0, 10.0]: max rel err = %.3e\n", (double)max_rel);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, fast_sinhf(0.0f));
    TEST_ASSERT_TRUE(isinf(fast_sinhf(88.0f)) && fast_sinhf(88.0f) > 0.0f);
    TEST_ASSERT_TRUE(isinf(fast_sinhf(-88.0f)) && fast_sinhf(-88.0f) < 0.0f);
    TEST_ASSERT_TRUE(isinf(fast_sinhf(INFINITY)) && fast_sinhf(INFINITY) > 0.0f);
    TEST_ASSERT_TRUE(isinf(fast_sinhf(-INFINITY)) && fast_sinhf(-INFINITY) < 0.0f);
    TEST_ASSERT_TRUE(isnan(fast_sinhf(NAN)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_min_max_clamp);
    RUN_TEST(test_fast_expf);
    RUN_TEST(test_fast_tanhf);
    RUN_TEST(test_fast_sinhf);
    return UNITY_END();
}

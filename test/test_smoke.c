/**
 * @file   test_smoke.c
 * @brief  Minimal Unity smoke test to verify host toolchain and sanitizers.
 */
#include "unity.h"

void setUp(void) {}
void tearDown(void) {}

static void test_smoke_pass(void)
{
    TEST_ASSERT_EQUAL_INT(1, 1);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_smoke_pass);
    return UNITY_END();
}

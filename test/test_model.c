/**
 * @file   test_model.c
 * @brief  Unity tests for model.h/.c physics primitives and 1 s plant_step.
 */
#include "model.h"
#include "ocv.h"
#include "params.h"
#include "unity.h"
#include <math.h>

void setUp(void) {}
void tearDown(void) {}

static void test_converter_power(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, converter_power(0.0f));

    /* Discharge: storage supplies more power than DC-link delivers (loss >= 0). */
    const float p_dis = converter_power(10000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10000.0f / 0.95f, p_dis);
    TEST_ASSERT_TRUE(p_dis - 10000.0f > 0.0f);

    /* Charge: storage absorbs less power than DC-link provides (loss >= 0). */
    const float p_chg = converter_power(-10000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -9500.0f, p_chg);
    TEST_ASSERT_TRUE(p_chg - (-10000.0f) > 0.0f);

    /* Inverse round-trip: converter_dc_power(converter_power(p)) == p. */
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 10000.0f, converter_dc_power(p_dis));
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, -10000.0f, converter_dc_power(p_chg));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, converter_dc_power(0.0f));
}

static void test_thevenin_current_and_cancellation(void)
{
    const float v_oc  = 330.0f;
    const float v_oc2 = v_oc * v_oc;
    float i_out       = -999.0f;

    /* Round-trip check: (V_oc - R*I)*I == P_term for discharge and charge. */
    static const float powers[] = {-50000.0f, -100.0f, 0.0f, 1.0f, 500.0f, 50000.0f};
    const size_t n              = sizeof(powers) / sizeof(powers[0]);

    for (size_t k = 0; k < n; k++) {
        const float pt = powers[k];
        TEST_ASSERT_TRUE(thevenin_current(pt, v_oc, v_oc2, FOUR_R_BAT, &i_out));
        TEST_ASSERT_FLOAT_WITHIN(1e-2f, pt, thevenin_power(i_out, v_oc, R_BAT));
    }

    /* Tiny power (1 W at 330 V): Citardauq root preserves precision where V - sqrt(disc) loses it. */
    TEST_ASSERT_TRUE(thevenin_current(1.0f, v_oc, v_oc2, FOUR_R_BAT, &i_out));
    const double exact_i = (330.0 - sqrt(330.0 * 330.0 - 0.5)) / 0.25;
    TEST_ASSERT_FLOAT_WITHIN(1e-8f, (float)exact_i, i_out);

    /* Voltage collapse (P_term > V^2 / 4R): returns false and leaves i_out untouched. */
    i_out = 42.0f;
    TEST_ASSERT_FALSE(thevenin_current(v_oc2 / FOUR_R_BAT + 100.0f, v_oc, v_oc2, FOUR_R_BAT, &i_out));
    TEST_ASSERT_EQUAL_FLOAT(42.0f, i_out);
}

static void test_sc_voltage_floor_and_negative_guard(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, V_SC_MAX, sc_voltage(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, V_SC_MAX * sqrtf(0.5f), sc_voltage(0.5f));
    TEST_ASSERT_EQUAL_FLOAT(V_SC_FLOOR, sc_voltage(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(V_SC_FLOOR, sc_voltage(-0.25f));
}

static void test_plant_step_matches_matlab(void)
{
    storage_diagnostics_t d;

    /* Case 1: discharge (soc_bat=0.6, soc_sc=0.5, T=40, T_env=40, p_req=60 kW, p_bat=25 kW). */
    storage_state_t s1 = {.soc_bat = 0.6f, .soc_sc = 0.5f, .temp_bat = 40.0f};
    TEST_ASSERT_TRUE(plant_step(&s1, 60000.0f, 25000.0f, 40.0f, &d));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.599542716f, s1.soc_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.483058719f, s1.soc_sc);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 40.0084689f, s1.temp_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 82.3111521f, d.i_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 169.806507f, d.i_sc);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 4985.14995f, d.p_loss);

    /* Case 2: regen braking (soc_bat=0.6, soc_sc=0.5, T=45, T_env=40, p_req=-40 kW, p_bat=-15 kW). */
    storage_state_t s2 = {.soc_bat = 0.6f, .soc_sc = 0.5f, .temp_bat = 45.0f};
    TEST_ASSERT_TRUE(plant_step(&s2, -40000.0f, -15000.0f, 40.0f, &d));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.600236098f, s2.soc_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.510470271f, s2.soc_sc);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 45.0017576f, s2.temp_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -42.4977064f, d.i_bat);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -104.946029f, d.i_sc);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 2600.22162f, d.p_loss);

    /* NULL diagnostics pointer is valid. */
    storage_state_t s3 = {.soc_bat = 0.6f, .soc_sc = 0.5f, .temp_bat = 40.0f};
    TEST_ASSERT_TRUE(plant_step(&s3, 60000.0f, 25000.0f, 40.0f, NULL));
    TEST_ASSERT_EQUAL_FLOAT(s1.soc_bat, s3.soc_bat);
    TEST_ASSERT_EQUAL_FLOAT(s1.soc_sc, s3.soc_sc);
    TEST_ASSERT_EQUAL_FLOAT(s1.temp_bat, s3.temp_bat);
}

static void test_plant_step_atomic_on_collapse(void)
{
    /* Battery feasible, but SC asked for 500 kW at low SoC -> collapse leaves state unchanged. */
    storage_state_t s = {.soc_bat = 0.6f, .soc_sc = 0.05f, .temp_bat = 40.0f};
    TEST_ASSERT_FALSE(plant_step(&s, 500000.0f, 0.0f, 40.0f, NULL));
    TEST_ASSERT_EQUAL_FLOAT(0.6f, s.soc_bat);
    TEST_ASSERT_EQUAL_FLOAT(0.05f, s.soc_sc);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, s.temp_bat);

    /* Battery asked for 500 kW -> collapse leaves state unchanged. */
    TEST_ASSERT_FALSE(plant_step(&s, 500000.0f, 500000.0f, 40.0f, NULL));
    TEST_ASSERT_EQUAL_FLOAT(0.6f, s.soc_bat);
    TEST_ASSERT_EQUAL_FLOAT(0.05f, s.soc_sc);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, s.temp_bat);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_converter_power);
    RUN_TEST(test_thevenin_current_and_cancellation);
    RUN_TEST(test_sc_voltage_floor_and_negative_guard);
    RUN_TEST(test_plant_step_matches_matlab);
    RUN_TEST(test_plant_step_atomic_on_collapse);
    return UNITY_END();
}

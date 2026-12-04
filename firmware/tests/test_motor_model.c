/* Motor model table, speed/voltage limits, current sensing scale and the
 * current envelope, all checked against the host JointConsole ranges. */
#include "test.h"
#include "motor_control.h"

static void test_models(void)
{
    /* MTYPE 1..4: 100-6, 100-36 (UE9017, 21 pole pairs), 86-6, 86-36 (UE6815, 13). */
    CHECK_EQ(motor_type_gear_ratio(MOTOR_TYPE_100_6), 6);
    CHECK_EQ(motor_type_gear_ratio(MOTOR_TYPE_100_36), 36);
    CHECK_EQ(motor_type_gear_ratio(MOTOR_TYPE_68_6), 6);
    CHECK_EQ(motor_type_gear_ratio(MOTOR_TYPE_68_36), 36);
    CHECK_EQ(motor_type_pole_pairs(MOTOR_TYPE_100_6), 21);
    CHECK_EQ(motor_type_pole_pairs(MOTOR_TYPE_100_36), 21);
    CHECK_EQ(motor_type_pole_pairs(MOTOR_TYPE_68_6), 13);
    CHECK_EQ(motor_type_pole_pairs(MOTOR_TYPE_68_36), 13);
    for (int t = 1; t <= 4; ++t) {
        motor_type_t type = (motor_type_t)t;
        /* Host rule: GEAR 6 for odd MTYPE else 36; POLES 21 for MTYPE<=2 else 13. */
        CHECK_EQ(motor_type_gear_ratio(type), (t & 1) ? 6 : 36);
        CHECK_EQ(motor_type_pole_pairs(type), t <= 2 ? 21 : 13);
        CHECK_EQ(motor_type_speed_limit_rpm(type, false), 2500);
        CHECK_EQ(motor_type_voltage_limit_permille(type, false), 1000);
        CHECK(motor_default_position_speed(type) <= motor_type_speed_limit_rpm(type, false));
        motor_position_hold_config_t hold = motor_default_position_hold(type);
        CHECK(motor_position_hold_config_valid(&hold));
    }
    CHECK_EQ(motor_type_speed_limit_rpm(MOTOR_TYPE_100_6, true), 3020);
    CHECK_EQ(motor_type_speed_limit_rpm(MOTOR_TYPE_100_36, true), 3020);
    CHECK_EQ(motor_type_speed_limit_rpm(MOTOR_TYPE_68_6, true), 3570);
    CHECK_EQ(motor_type_speed_limit_rpm(MOTOR_TYPE_68_36, true), 3570);
    CHECK_EQ(motor_type_voltage_limit_permille(MOTOR_TYPE_100_6, true), 1350);
    CHECK_EQ(motor_type_voltage_limit_permille(MOTOR_TYPE_68_36, true), 1154);
    CHECK(MOTOR_SPEED_ABSOLUTE_LIMIT_RPM == 3570);
    CHECK(MOTOR_VOLTAGE_LIMIT_MIN_PERMILLE == 20U);
    CHECK(MOTOR_VOLTAGE_LIMIT_MAX_PERMILLE == 1350U);
}

static void test_current_sense_scale(void)
{
    /* CP2624 V02: 0.5 mOhm shunt, (43k + 7.5k) / (620 + 390) = 50 V/V. */
    CHECK_EQ(MOTOR_CURRENT_SENSE_SHUNT_UOHM, 500);
    CHECK_EQ(MOTOR_CURRENT_SENSE_GAIN_Q1000, 50000);
    CHECK_EQ(MOTOR_CURRENT_SENSE_UV_PER_A, 25000);
    /* 1.65 V of headroom per side covers the 2 A firmware current cap many times. */
    CHECK(1650000UL / MOTOR_CURRENT_SENSE_UV_PER_A > (unsigned long)MOTOR_CURRENT_CONFIG_MAX_MA / 1000UL * 10UL);
    /* PWM: 20 kHz centre aligned at 150 MHz, 1 us dead time. */
    CHECK_EQ(MOTOR_PWM_ARR, 3749);
    CHECK_EQ(MOTOR_DEADTIME_TIMER_TICKS, 150);
}

static void test_loop_and_current_config(void)
{
    motor_loop_config_t loop = MOTOR_LOOP_CONFIG_DEFAULT;
    CHECK(motor_loop_config_valid(&loop));
    loop.speed_kp = 499; CHECK(!motor_loop_config_valid(&loop));
    loop.speed_kp = 5000; loop.speed_ki = 10000; loop.position_kp = 55; loop.speed_window_ms = 40;
    CHECK(motor_loop_config_valid(&loop));
    loop.speed_ki = 10001; CHECK(!motor_loop_config_valid(&loop));
    CHECK(!motor_loop_config_valid(NULL));

    motor_current_config_t c = MOTOR_CURRENT_CONFIG_DEFAULT;
    CHECK(motor_current_config_valid(&c));
    CHECK_EQ(c.continuous_ma, 800);
    CHECK_EQ(c.peak_ms, 0);
    c.continuous_ma = 2000; c.peak_ma = 2000; CHECK(motor_current_config_valid(&c));
    c.peak_ma = 2001; CHECK(!motor_current_config_valid(&c));
    CHECK(!motor_current_config_valid(NULL));
}

static void test_current_budget(void)
{
    motor_current_config_t c = {800U, 1600U, 100U, 500U, 5000U, 5000U};
    motor_current_budget_t b = {0U, 0U};
    CHECK_EQ(motor_current_budget_limit(&c, &b), 1600);
    /* Above continuous for the whole peak time: the limit falls back. */
    for (int i = 0; i < 100; ++i) { motor_current_budget_tick(&c, &b, 1500, 1500, true); }
    CHECK_EQ(b.used_ms, 100);
    CHECK_EQ(motor_current_budget_limit(&c, &b), 800);
    /* Commanded current also consumes budget, even if measured is low. */
    motor_current_budget_t b2 = {0U, 0U};
    motor_current_budget_tick(&c, &b2, 0, -1000, true);
    CHECK_EQ(b2.used_ms, 1);
    /* Recovery needs recovery_ms at or below 80% of continuous. */
    for (int i = 0; i < 499; ++i) { motor_current_budget_tick(&c, &b, 600, 600, true); }
    CHECK_EQ(motor_current_budget_limit(&c, &b), 800);
    motor_current_budget_tick(&c, &b, 600, 600, true);
    CHECK_EQ(b.used_ms, 0);
    CHECK_EQ(motor_current_budget_limit(&c, &b), 1600);
    /* Between 80% and 100% neither consumes nor recovers. */
    b.used_ms = 50; b.cool_ms = 10;
    motor_current_budget_tick(&c, &b, 700, 0, true);
    CHECK_EQ(b.used_ms, 50);
    CHECK_EQ(b.cool_ms, 0);
    /* Invalid measurement never replenishes the budget. */
    b.cool_ms = 400;
    motor_current_budget_tick(&c, &b, 0, 0, false);
    CHECK_EQ(b.cool_ms, 0);
    /* No peak configured: the limit is always the continuous current. */
    motor_current_config_t flat = MOTOR_CURRENT_CONFIG_DEFAULT;
    motor_current_budget_t fresh = {0U, 0U};
    CHECK_EQ(motor_current_budget_limit(&flat, &fresh), 800);
}

void test_motor_model(void)
{
    test_models();
    test_current_sense_scale();
    test_loop_and_current_config();
    test_current_budget();
}

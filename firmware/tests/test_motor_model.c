/* Motor model table, speed/voltage limits, current sensing scale and the
 * current envelope, all checked against the host JointConsole ranges. */
#include "test.h"
#include "motor_control.h"
#include "if_speed.h"
#include "joint_position_control.h"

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
    /* 1.65 V of headroom per side (66 A) covers the largest ceiling (40 A) and its 45 A trip. */
    CHECK(1650000UL / MOTOR_CURRENT_SENSE_UV_PER_A > (unsigned long)MOTOR_CURRENT_CONFIG_MAX_MA / 1000UL + 5UL);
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
    /* Each motor goes up to its own ceiling: UE9017 40 A, UE6815 21 A. */
    CHECK_EQ(motor_type_current_max_ma(MOTOR_TYPE_100_6), 40000);
    CHECK_EQ(motor_type_current_max_ma(MOTOR_TYPE_100_36), 40000);
    CHECK_EQ(motor_type_current_max_ma(MOTOR_TYPE_68_6), 21000);
    /* Defaults: ICC = ICP = the ceiling, no peak time; the hold current too. */
    {
        motor_current_config_t d9 = motor_default_current_config(MOTOR_TYPE_100_36);
        CHECK_EQ(d9.continuous_ma, 40000); CHECK_EQ(d9.peak_ma, 40000); CHECK_EQ(d9.peak_ms, 0);
        CHECK(motor_current_config_fits(&d9, motor_type_current_max_ma(MOTOR_TYPE_100_36)));
        motor_current_config_t d6 = motor_default_current_config(MOTOR_TYPE_68_6);
        CHECK_EQ(d6.continuous_ma, 21000); CHECK_EQ(d6.peak_ma, 21000);
        CHECK(motor_current_config_fits(&d6, motor_type_current_max_ma(MOTOR_TYPE_68_6)));
        motor_position_hold_config_t h9 = motor_default_position_hold(MOTOR_TYPE_100_6);
        motor_position_hold_config_t h6 = motor_default_position_hold(MOTOR_TYPE_68_36);
        CHECK_EQ(h9.current_ma, 40000); CHECK_EQ(h9.stiffness_ma_degree, 91);
        CHECK_EQ(h6.current_ma, 21000); CHECK_EQ(h6.stiffness_ma_degree, 80);
        CHECK(motor_position_hold_config_valid(&h9) && motor_position_hold_config_valid(&h6));
    }
    CHECK_EQ(motor_type_current_max_ma(MOTOR_TYPE_68_36), 21000);
    c.continuous_ma = 21000; c.peak_ma = 21000;
    CHECK(motor_current_config_fits(&c, motor_type_current_max_ma(MOTOR_TYPE_68_6)));
    c.peak_ma = 21001; CHECK(!motor_current_config_fits(&c, motor_type_current_max_ma(MOTOR_TYPE_68_6)));
    CHECK(motor_current_config_fits(&c, motor_type_current_max_ma(MOTOR_TYPE_100_6)));
    c.continuous_ma = 40000; c.peak_ma = 40000; CHECK(motor_current_config_valid(&c));
    CHECK(motor_current_config_fits(&c, motor_type_current_max_ma(MOTOR_TYPE_100_36)));
    c.peak_ma = 40001; CHECK(!motor_current_config_valid(&c));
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

static void test_if_speed(void)
{
    /* Ramp: 200 rpm/s, exact landing, both directions, through zero. */
    CHECK_EQ(if_speed_step(0, 100000, IF_SPEED_ACCEL_MRPM_PER_MS), 200);
    CHECK_EQ(if_speed_step(99900, 100000, IF_SPEED_ACCEL_MRPM_PER_MS), 100000);
    CHECK_EQ(if_speed_step(100000, 100000, IF_SPEED_ACCEL_MRPM_PER_MS), 100000);
    CHECK_EQ(if_speed_step(100, -100000, IF_SPEED_ACCEL_MRPM_PER_MS), -100);
    int32_t speed = 0; unsigned ms = 0;
    while (speed != 100000 && ms < 10000U) { speed = if_speed_step(speed, 100000, IF_SPEED_ACCEL_MRPM_PER_MS); ++ms; }
    CHECK_EQ(ms, 500U); /* 100 rpm in 0.5 s */

    /* Start hold: 600 ms, longer until the current is full, then latched. */
    CHECK_EQ(if_speed_align_step(0, 0, 2000), 1);
    CHECK_EQ(if_speed_align_step(IF_SPEED_ALIGN_MS - 1U, 2000, 2000), IF_SPEED_ALIGN_MS);
    CHECK_EQ(if_speed_align_step(IF_SPEED_ALIGN_MS - 1U, 5999, 20000), IF_SPEED_ALIGN_MS - 1U);
    CHECK_EQ(if_speed_align_step(IF_SPEED_ALIGN_MS, 0, 20000), IF_SPEED_ALIGN_MS);
    {
        /* 30 A at the motor's 10 A/s ramp (1 mA per 0.1 ms): turns at 3 s, not 0.6 s. */
        uint16_t hold = 0; int32_t current = 0; ms = 0;
        while (hold < IF_SPEED_ALIGN_MS && ms < 10000U) {
            current = current + 10 > 30000 ? 30000 : current + 10;
            hold = if_speed_align_step(hold, current, 30000);
            ++ms;
        }
        CHECK_EQ(ms, 3000U);
        hold = 0; current = 0; ms = 0; /* 2 A is full long before 0.6 s */
        while (hold < IF_SPEED_ALIGN_MS && ms < 10000U) {
            current = current + 10 > 2000 ? 2000 : current + 10;
            hold = if_speed_align_step(hold, current, 2000);
            ++ms;
        }
        CHECK_EQ(ms, IF_SPEED_ALIGN_MS);
    }

    /* Phase step: 100 rpm on 21 pole pairs = 35 Hz electrical at 20 kHz PWM. */
    uint32_t step = if_speed_phase_increment(100000, 21U, 20000U);
    CHECK_EQ(step, 7516192U); /* 35 / 20000 * 2^32 */
    uint64_t turns = (uint64_t)step * 20000U; /* one second of PWM periods */
    CHECK(turns >= 35ULL * 4294967296ULL - 20000ULL && turns <= 35ULL * 4294967296ULL);
    CHECK_EQ(if_speed_phase_increment(-100000, 21U, 20000U), (uint32_t)(-(int64_t)7516192));
    CHECK_EQ(if_speed_phase_increment(0, 13U, 20000U), 0U);
    /* Fastest case: RMAX 3570 rpm on 21 pole pairs stays well inside half a turn per period. */
    CHECK(if_speed_phase_increment(3570000, 21U, 20000U) < 0x80000000UL);
    CHECK(if_speed_phase_increment(3570000, 21U, 20000U) > 0U);

    /* Step-out guard: only with a measured speed, only above 20 rpm, leaky. */
    CHECK_EQ(if_speed_slip_count(0, 100000, 0, false), 0);
    CHECK_EQ(if_speed_slip_count(0, 15000, 0, true), 0);
    CHECK_EQ(if_speed_slip_count(0, 100000, 40000, true), 1);
    CHECK_EQ(if_speed_slip_count(0, -100000, 49999, true), 1);
    CHECK_EQ(if_speed_slip_count(5, 100000, -95000, true), 4);
    CHECK_EQ(if_speed_slip_count(0, 100000, 100000, true), 0);
    uint16_t count = 0;
    for (unsigned i = 0; i < 4000U; ++i) { /* in step, brief lag swings: never trips */
        count = if_speed_slip_count(count, 100000, (i % 10U) < 3U ? 30000 : 100000, true);
    }
    CHECK(count < 10U);
    count = 0; ms = 0;
    while (count < IF_SPEED_SLIP_TRIP_COUNT && ms < 10000U) { /* out of step: shaking around zero */
        count = if_speed_slip_count(count, 100000, (ms % 10U) < 2U ? 80000 : 5000, true);
        ++ms;
    }
    CHECK(ms > 1000U && ms < 2000U);
}

/* A position move of the reference alone (2 kHz, the rotor follows it
 * exactly): soft start, 200 deg/s^2 at the output, on the target. */
static void soft_move(uint8_t gear, int64_t counts, uint16_t max_rpm)
{
    const int32_t full = (int32_t)joint_position_accel(gear) * 1000 / 2000;
    int32_t speed = 0, last_step = 0, hardest = 0, first = 0, jerk = 0;
    uint32_t step_q = 0U;
    int64_t at_m = 0; /* counts * 1000 * 1000 */
    int ticks = 0, arrived = 0;
    for (; ticks < 40000 && !arrived; ++ticks) {
        int64_t error = counts - at_m / 1000000;
        int32_t want = joint_position_velocity_gain(error, max_rpm, 40U, joint_position_accel(gear));
        int32_t next = joint_soft_ramp(speed, want, full, &step_q), step = next - speed;
        if (ticks < 10 && step > first) { first = step; }
        if (step > hardest) { hardest = step; }
        if (step > 0 && step - last_step > jerk) { jerk = step - last_step; }
        last_step = step > 0 ? step : 0;
        speed = next;
        at_m += (int64_t)speed * 16384 * 1000 / (60 * 2000);
        CHECK(speed <= max_rpm * 1000);
        arrived = error <= 2 && error >= -2;
    }
    CHECK(arrived);
    CHECK(hardest <= full);
    CHECK(first <= full / 50 + 1); /* 5 ms in: not a fiftieth of it yet */
    CHECK(jerk <= full / 300 + 2);
}

static void test_position_motion(void)
{
    CHECK_EQ(joint_position_accel(6U), 200);   /* 200 deg/s^2 at the output */
    CHECK_EQ(joint_position_accel(36U), 1000); /* 167 deg/s^2 */
    soft_move(36U, 36LL * 16384 / 4, 1000U);
    soft_move(36U, 36LL * 16384, 2500U);
    soft_move(6U, 6LL * 16384 / 4, 500U);
    soft_move(6U, 6LL * 16384 * 3, 150U);
    /* Slowing down and turning round follow the envelope at once. */
    uint32_t q = 5000U;
    CHECK_EQ(joint_soft_ramp(100000, 0, 500, &q), 99500);
    CHECK_EQ(q, 0U);
    CHECK_EQ(joint_soft_ramp(-100000, 50000, 500, &q), -99500);
    CHECK_EQ(joint_soft_ramp(200, 0, 500, &q), 0);
    CHECK_EQ(joint_soft_ramp(0, 0, 500, &q), 0);
    CHECK_EQ(joint_soft_ramp(0, -100000, 500, &q), -1);
    CHECK(q > 0U);
}

void test_motor_model(void)
{
    test_position_motion();
    test_if_speed();
    test_models();
    test_current_sense_scale();
    test_loop_and_current_config();
    test_current_budget();
}

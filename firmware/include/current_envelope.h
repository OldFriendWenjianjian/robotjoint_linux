#ifndef CURRENT_ENVELOPE_H
#define CURRENT_ENVELOPE_H
#include <stdbool.h>
#include <stdint.h>

/* Iq command units are mA, not DC bus current. These are commissioning
 * bounds, not the motor's rated continuous-current specification. */
typedef struct {
    uint16_t continuous_ma, peak_ma, peak_ms, recovery_ms;
    uint16_t rise_ma_s, fall_ma_s;
} motor_current_config_t;
/* ICC/ICP go up to the motor's ceiling (phase peak): the datasheet's
 * instantaneous maximum, UE6815 15 Arms = 21 A, UE9017 36 Arms = 51 A held
 * to 40 A by the V02 board (hardware comparator near 50 A). Above the rated
 * current (UE9017 12 Arms = 17 A, UE6815 5 Arms = 7 A) the motor heats:
 * short runs only. IRATE/IFRATE 100..20000 mA/s. A motor's default is its
 * ceiling (motor_default_current_config); this one (0.8 A) is only the
 * value before any motor is chosen. */
#define MOTOR_CURRENT_CONFIG_DEFAULT {800U, 800U, 0U, 2000U, 5000U, 5000U}
#define MOTOR_UE9017_CURRENT_MAX_MA 40000
#define MOTOR_UE6815_CURRENT_MAX_MA 21000
/* The largest ceiling of any motor; motor_current_config_fits() applies the motor's own. */
#define MOTOR_CURRENT_CONFIG_MAX_MA MOTOR_UE9017_CURRENT_MAX_MA
#define MOTOR_CURRENT_RATE_MAX_MA_S 20000U
typedef struct { uint16_t used_ms, cool_ms; } motor_current_budget_t;

static inline bool motor_current_config_valid(const motor_current_config_t *c)
{
    return c && c->continuous_ma >= 200U && c->continuous_ma <= MOTOR_CURRENT_CONFIG_MAX_MA &&
        c->peak_ma >= c->continuous_ma && c->peak_ma <= MOTOR_CURRENT_CONFIG_MAX_MA &&
        c->peak_ms <= 1000U && c->recovery_ms >= 500U && c->recovery_ms <= 10000U &&
        c->rise_ma_s >= 100U && c->rise_ma_s <= MOTOR_CURRENT_RATE_MAX_MA_S &&
        c->fall_ma_s >= 100U && c->fall_ma_s <= MOTOR_CURRENT_RATE_MAX_MA_S &&
        c->rise_ma_s % 100U == 0U && c->fall_ma_s % 100U == 0U;
}
/* Valid, and within the motor's ceiling (mA). */
static inline bool motor_current_config_fits(const motor_current_config_t *c, uint32_t max_ma)
{
    return motor_current_config_valid(c) && c->peak_ma <= max_ma;
}
static inline uint16_t motor_current_budget_limit(const volatile motor_current_config_t *c,
                                                 const volatile motor_current_budget_t *b)
{
    return c->peak_ms && b->used_ms < c->peak_ms ? c->peak_ma : c->continuous_ma;
}
static inline uint32_t current_magnitude(int32_t value)
{
    return value < 0 ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}
/* Called every millisecond, including stopped periods. A STOP/START does not
 * replenish peak time. Both measured and commanded current consume budget. */
static inline void motor_current_budget_tick(const volatile motor_current_config_t *c,
    volatile motor_current_budget_t *b, int32_t measured, int32_t commanded, bool valid)
{
    uint32_t load = current_magnitude(measured), ref = current_magnitude(commanded);
    if (ref > load) { load = ref; }
    if (!valid) { b->cool_ms = 0U; return; }
    if (load > c->continuous_ma) {
        if (b->used_ms < 1000U) { ++b->used_ms; }
        b->cool_ms = 0U;
    } else if (load <= (uint32_t)c->continuous_ma * 4U / 5U) {
        if (b->cool_ms < c->recovery_ms) { ++b->cool_ms; }
        if (b->cool_ms >= c->recovery_ms) { b->used_ms = 0U; }
    } else { b->cool_ms = 0U; }
}
#endif

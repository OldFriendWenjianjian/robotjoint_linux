#ifndef JOINT_MOTION_H
#define JOINT_MOTION_H

#include <stdint.h>

/* Braking envelope in motor encoder counts. Integer square root avoids
 * floating point in the ISR; cap the operand before narrowing to 32 bits. */
static inline uint32_t joint_isqrt(uint32_t value)
{
    uint32_t result = 0, bit = 1UL << 30;
    while (bit > value) { bit >>= 2; }
    while (bit) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else { result >>= 1; }
        bit >>= 2;
    }
    return result;
}

/* Motor rpm/s a position move speeds up and brakes with: 200 deg/s^2 at the
 * output, as the arm mode (easy on the gear and the motor shaft), at most
 * 1000. A 6:1 gear at 1000 rpm/s was 1000 deg/s^2. */
static inline uint16_t joint_position_accel(uint8_t gear_ratio)
{
    unsigned rpm_s = 100U * gear_ratio / 3U;
    return (uint16_t)(rpm_s > 1000U ? 1000U : (rpm_s ? rpm_s : 1U));
}

/* One tick of a position move's speed. Speeding up, the step per tick grows
 * to full over JOINT_SOFT_TICKS and fades again before the target speed: the
 * torque swells instead of stepping. Slowing down follows at once (the
 * braking envelope below must not be overrun). step_q: Q10, 0 at rest. */
#define JOINT_SOFT_TICKS 600U /* 0.3 s at 2 kHz */
static inline int32_t joint_soft_ramp(int32_t speed, int32_t target, int32_t full, uint32_t *step_q)
{
    int32_t delta = target - speed;
    if (delta == 0 || (speed > 0 && delta < 0) || (speed < 0 && delta > 0)) {
        *step_q = 0U;
        return speed + (delta > full ? full : (delta < -full ? -full : delta));
    }
    uint32_t left = (uint32_t)(delta < 0 ? -delta : delta), top = (uint32_t)full * 1024U;
    *step_q += top / JOINT_SOFT_TICKS;
    if (*step_q > top) { *step_q = top; }
    uint64_t square = 2ULL * left * (uint32_t)full / JOINT_SOFT_TICKS; /* v^2 = 2 jerk left */
    uint32_t fade = joint_isqrt(square > UINT32_MAX ? UINT32_MAX : (uint32_t)square);
    uint32_t step = *step_q / 1024U;
    if (step > fade) { step = fade; }
    if (step < 1U) { step = 1U; }
    if (step > left) { step = left; }
    return delta > 0 ? speed + (int32_t)step : speed - (int32_t)step;
}

static inline int32_t joint_position_velocity_gain(int64_t error, uint16_t max_rpm,
                                                  uint16_t kp_mrpm_per_count, uint16_t accel_rpm_s)
{
    int64_t distance = error < 0 ? (error == INT64_MIN ? INT64_MAX : -error) : error;
    if (distance <= 2) { return 0; }
    /* v^2=2*a*distance*60/16384, in rpm^2. */
    uint32_t cap = (uint32_t)max_rpm * max_rpm;
    uint64_t square = distance > 1000000000LL ? cap :
        (uint64_t)distance * 120ULL * accel_rpm_s / 16384U;
    uint32_t velocity = joint_isqrt(square > cap ? cap : (uint32_t)square) * 1000U;
    /* P approach removes the integer sqrt dead zone and settles softly. */
    int64_t proportional = distance > 1000000000LL ? INT32_MAX :
        distance * kp_mrpm_per_count;
    if (proportional < velocity) { velocity = (uint32_t)proportional; }
    return error < 0 ? -(int32_t)velocity : (int32_t)velocity;
}

#endif

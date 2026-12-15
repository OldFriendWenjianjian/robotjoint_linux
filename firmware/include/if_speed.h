#ifndef IF_SPEED_H
#define IF_SPEED_H
#include <stdbool.h>
#include <stdint.h>

/* Encoder-free speed (IFSPEED, "I/F" control): the current loop drives a
 * current vector of fixed size (the ICC setting) along a virtual d axis that
 * turns at the commanded speed. The rotor follows it like a synchronous
 * motor: it lags until the torque of that lag carries the load. The speed is
 * exact as long as the load stays below the torque of that current; above
 * it the rotor falls out of step. No encoder, calibration or saved position
 * is used. */

/* Before turning: the current rises at 10 A/s with the vector held at 0°, so
 * the rotor settles onto it (up to half an electrical turn). The vector turns
 * after at least this long and only once the current is full, so a heavy
 * load starts with all of it (40 A: 4 s). */
#define IF_SPEED_ALIGN_MS          600U
/* Field acceleration on the motor shaft: 200 rpm/s. */
#define IF_SPEED_ACCEL_MRPM_PER_MS 200
/* Step-out guard, only when an encoder does report a speed: the rotor is
 * behind when it turns at less than half the field speed. */
#define IF_SPEED_SLIP_MIN_MRPM     20000
#define IF_SPEED_SLIP_TRIP_COUNT   1000U

/* One 1 ms step of the start hold; the vector turns once it returns
 * IF_SPEED_ALIGN_MS, and from then on it stays there. */
static inline uint16_t if_speed_align_step(uint16_t align_ms, int32_t current_ma, int32_t target_ma)
{
    if (align_ms >= IF_SPEED_ALIGN_MS) { return align_ms; }
    if (align_ms + 1U < IF_SPEED_ALIGN_MS || current_ma >= target_ma) { return (uint16_t)(align_ms + 1U); }
    return align_ms;
}

/* One 1 ms ramp step of the field speed toward the target. */
static inline int32_t if_speed_step(int32_t speed_mrpm, int32_t target_mrpm, int32_t step_mrpm)
{
    if (target_mrpm > speed_mrpm) {
        return target_mrpm - speed_mrpm > step_mrpm ? speed_mrpm + step_mrpm : target_mrpm;
    }
    if (target_mrpm < speed_mrpm) {
        return speed_mrpm - target_mrpm > step_mrpm ? speed_mrpm - step_mrpm : target_mrpm;
    }
    return speed_mrpm;
}

/* Phase-accumulator step per PWM period (2^32 = one electrical turn). A
 * negative speed gives the two's-complement step, which turns backwards. */
static inline uint32_t if_speed_phase_increment(int32_t speed_mrpm, uint32_t pole_pairs,
                                                uint32_t pwm_hz)
{
    int64_t step = (int64_t)speed_mrpm * (int64_t)pole_pairs * 4294967296LL /
                   (60000LL * (int64_t)pwm_hz);
    return (uint32_t)step;
}

/* Leaky step-out counter, one call per millisecond: counts up while the
 * encoder speed is under half the field speed, down otherwise. A rotor that
 * has dropped out of step only shakes, so it is behind most of the time;
 * the lag swing of a rotor that is still in step is brief. */
static inline uint16_t if_speed_slip_count(uint16_t count, int32_t field_mrpm,
                                           int32_t measured_mrpm, bool measured_valid)
{
    int32_t field = field_mrpm < 0 ? -field_mrpm : field_mrpm;
    int32_t measured = measured_mrpm < 0 ? -measured_mrpm : measured_mrpm;
    bool behind = measured_valid && field >= IF_SPEED_SLIP_MIN_MRPM && measured < field / 2;
    if (behind) { return count < 0xFFFFU ? (uint16_t)(count + 1U) : count; }
    return count ? (uint16_t)(count - 1U) : 0U;
}
#endif

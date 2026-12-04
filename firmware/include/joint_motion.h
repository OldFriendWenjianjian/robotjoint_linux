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

static inline int32_t joint_position_velocity_gain(int64_t error, uint16_t max_rpm,
                                                  uint16_t kp_mrpm_per_count)
{
    int64_t distance = error < 0 ? (error == INT64_MIN ? INT64_MAX : -error) : error;
    if (distance <= 2) { return 0; }
    /* a=1000 motor rpm/s; v^2=2*a*distance*60/16384, in rpm^2. */
    uint32_t cap = (uint32_t)max_rpm * max_rpm;
    uint64_t square = distance > 1000000000LL ? cap :
        (uint64_t)distance * 120000ULL / 16384U;
    uint32_t velocity = joint_isqrt(square > cap ? cap : (uint32_t)square) * 1000U;
    /* P approach removes the integer sqrt dead zone and settles softly. */
    int64_t proportional = distance > 1000000000LL ? INT32_MAX :
        distance * kp_mrpm_per_count;
    if (proportional < velocity) { velocity = (uint32_t)proportional; }
    return error < 0 ? -(int32_t)velocity : (int32_t)velocity;
}

static inline int32_t joint_position_velocity(int64_t error, uint16_t max_rpm)
{
    return joint_position_velocity_gain(error, max_rpm, 40U);
}

#endif

#ifndef JOINT_POSITION_CONTROL_H
#define JOINT_POSITION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "joint_motion.h"

/* Blend into endpoint regulation over the final quarter motor revolution.
 * Distance, rather than a lagging velocity ramp, selects the damping. */
static inline uint16_t joint_position_endpoint_weight(int64_t error)
{
    if (error >= 4096 || error <= -4096) { return 0U; }
    int32_t distance = (int32_t)(error < 0 ? -error : error);
    if (distance <= 2048) { return 1000U; }
    return (uint16_t)((4096 - distance) * 1000 / 2048);
}

/* Preserve the configured travel gain and blend to the independent endpoint
 * damping. Both arguments use 0.001 mA/rpm. Signed math permits lower damping. */
static inline uint16_t joint_position_speed_gain(uint16_t configured,
                                               uint16_t endpoint, int64_t error)
{
    return (uint16_t)(configured +
        ((int32_t)endpoint - configured) * joint_position_endpoint_weight(error) / 1000);
}

/* K[mA/degree] / D[mA/rpm] -> target mRPM/count. With Iq=D*(vref-v),
 * the unsaturated endpoint law becomes K*angle_error-D*measured_rpm.
 * The normal velocity/braking envelope bounds vref before the current PI. */
static inline int32_t joint_position_stiffness_velocity(int64_t error, uint16_t max_rpm,
                                                       uint16_t stiffness, uint16_t damping,
                                                       uint16_t accel_rpm_s)
{
    int32_t envelope = joint_position_velocity_gain(error, max_rpm, UINT16_MAX, accel_rpm_s);
    if (envelope == 0) { return 0; }
    if (error > 1000000000LL || error < -1000000000LL) { return envelope; }
    int64_t desired = error * stiffness * 360000LL / (16384UL * damping);
    if (envelope >= 0) { return desired < envelope ? (int32_t)desired : envelope; }
    return desired > envelope ? (int32_t)desired : envelope;
}

/* Entry uses the existing 150 ms arrival qualification (within 8 counts,
 * span <=4). Release at 16 counts prevents encoder noise from repeatedly
 * restarting correction. The commanded position is never moved. */
static inline bool joint_position_hold_update(bool holding, uint16_t arrived_ms,
                                              int64_t error)
{
    if (error < -16 || error > 16) { return false; }
    return holding || (arrived_ms >= 150U && error >= -8 && error <= 8);
}

/* Called every millisecond. A 2 ms velocity window quantizes one encoder
 * count to about 1.83 rpm, so a <1 rpm threshold rejects normal +/-1-count
 * standstill noise. Require a bounded position span throughout dwell instead.
 * Four counts in 150 ms bounds drift to about 0.098 motor rpm. */
static inline uint16_t joint_position_reached_duration(bool valid, int64_t error,
    uint16_t duration, int16_t *minimum, int16_t *maximum)
{
    if (!valid || error < -8 || error > 8) { return 0U; }
    int16_t value = (int16_t)error;
    if (duration == 0U) { *minimum = value; *maximum = value; }
    if (value < *minimum) { *minimum = value; }
    if (value > *maximum) { *maximum = value; }
    if (*maximum - *minimum > 4) {
        *minimum = value; *maximum = value; return 1U;
    }
    return duration < 1000U ? duration + 1U : 1000U;
}

#endif

#ifndef JOINT_FAULT_H
#define JOINT_FAULT_H
#include <stdint.h>

typedef struct {
    uint32_t faults, mode;
    int32_t speed_mrpm, target_mrpm, iq_ma, iq_reference_ma;
    int32_t u_ma, v_ma, w_ma;
    uint32_t bus_mv, calibration_reason;
    int32_t vd_permille, vq_permille;
    uint32_t encoder_angle, encoder_zero, electrical_angle;
    int64_t position_counts;
} joint_fault_snapshot_t;

enum {
    JC_CAL_FAST_ENTRY = 1,
    JC_CAL_ALIGN_UNSTABLE,
    JC_CAL_ZERO_CONFIG,
    JC_CAL_PROBE_ARM,
    JC_CAL_PRE_SETTLE,
    JC_CAL_WRONG_DIRECTION,
    JC_CAL_NO_MOVEMENT,
    JC_CAL_ZERO_FLIP,
    JC_CAL_LOOP_ENTRY,
    JC_CAL_POST_SETTLE
};
#endif

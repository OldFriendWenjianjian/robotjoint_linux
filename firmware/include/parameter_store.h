#ifndef PARAMETER_STORE_H
#define PARAMETER_STORE_H
#include "motor_control.h"

/* Versioned configuration only: no enable, targets, calibration or position.
 * flags: bit 0 performance, bit 1 position limits, bit 2 load at boot,
 * bit 3 saved with the motor's ceiling as the current default (without it
 * the current settings load as that default). */
#define PARAMETER_FLAG_PERFORMANCE  1U
#define PARAMETER_FLAG_LIMITS       2U
#define PARAMETER_FLAG_PROFILE      4U
#define PARAMETER_FLAG_FULL_CURRENT 8U
typedef struct {
    uint32_t binding, uid[3];
    uint16_t motor, flags;
    motor_loop_config_t loops;
    motor_current_config_t current;
    uint16_t position_speed, voltage_limit, start_modulation, reserved0;
    int32_t position_min, position_max;
    motor_position_hold_config_t hold;
    uint16_t reserved1;
} parameter_data_t;
typedef struct {
    uint32_t magic, version, sequence, reserved;
    parameter_data_t data;
    uint32_t crc, padding, commit, commit_inverse;
} parameter_record_t;
typedef struct {
    void *context;
    bool (*read)(void *, unsigned, parameter_record_t *);
    bool (*erase)(void *, unsigned);
    bool (*program)(void *, unsigned, unsigned, const uint32_t *);
} parameter_io_t;
bool parameter_data_valid(const parameter_data_t *);
bool parameter_record_valid(const parameter_record_t *);
/* Newest valid record of the two slots; false means "no saved parameters". */
bool parameter_store_read(const parameter_io_t *, parameter_record_t *);
bool parameter_store_write(const parameter_io_t *, const parameter_data_t *);
const parameter_io_t *parameter_flash_io(void);
#endif

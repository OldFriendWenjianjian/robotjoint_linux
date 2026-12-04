#ifndef CALIBRATION_STORE_H
#define CALIBRATION_STORE_H
#include <stdbool.h>
#include <stdint.h>

/* One physical assembly is saved. A different motor/encoder installation or
 * phase connection requires recalibration, even when the model is identical. */
typedef struct {
    uint32_t binding, uid[3];
    uint16_t motor_type, poles, gear, zero;
    int32_t direction;
    uint32_t valid;
} calibration_data_t;
typedef struct {
    uint32_t magic, version, sequence, reserved;
    calibration_data_t data;
    uint32_t crc, padding;
    uint32_t commit, commit_inverse;
} calibration_record_t;
typedef struct {
    void *context;
    bool (*read)(void *, unsigned, calibration_record_t *);
    bool (*erase)(void *, unsigned);
    bool (*program)(void *, unsigned, unsigned, const uint32_t *);
} calibration_io_t;
bool calibration_record_valid(const calibration_record_t *r);
bool calibration_store_read(const calibration_io_t *io, calibration_record_t *r);
bool calibration_store_write(const calibration_io_t *io, const calibration_data_t *data);
const calibration_io_t *calibration_flash_io(void);
bool calibration_flash_supported(void);
void calibration_board_uid(uint32_t uid[3]);
#endif

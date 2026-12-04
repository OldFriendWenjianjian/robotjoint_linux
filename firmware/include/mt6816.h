#ifndef MT6816_H
#define MT6816_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint16_t raw_angle;
    bool io_ok;
    bool parity_ok;
    bool no_magnet;
    /* TIM2 timestamp of the successful first 0x03 frame, not a later 0x04
     * frame or a failed attempt. Angle-pair latch timing is tied to 0x03. */
    uint32_t sample_cycle;
    /* First high-register frame of this same successful attempt. Retained
     * to distinguish sensor latch timing from a preempted low-register read. */
    uint32_t first_frame_cycle;
    uint32_t low_frame_cycle;
} mt6816_sample_t;

void mt6816_init(void);

/* io_ok also requires the two 0x03 reads around 0x04 to match. Returns true
 * only for a coherent, parity-valid sample with an adequate magnetic field.
 * A non-null sample always receives diagnostics. */
bool mt6816_read(mt6816_sample_t *sample);

#endif

#ifndef FLASH_LAYOUT_H
#define FLASH_LAYOUT_H

/* STM32G473CE, 512 KiB in dual-bank mode (OPTR DBANK=1): two 256 KiB banks
 * of 128 x 2 KiB pages. The program image stays in bank 1; the linker script
 * stops FLASH at 0x08040000. Bank 2 holds data so the bank-1 ISR code keeps
 * running during erase/program (read-while-write).
 *
 *   bank-2 page  address range            owner
 *   114..115     0x08079000..0x08079FFF   swing-arm calibration (ARM.md), may be
 *                                         written while the arm holds (PWM on)
 *   116..117     0x0807A000..0x0807AFFF   accumulated position journal
 *   118..119     0x0807B000..0x0807BFFF   parameters (two slots)
 *   120..121     0x0807C000..0x0807CFFF   electrical-angle calibration
 *   122..127     0x0807D000..0x0807FFFF   robot_joint3 data, reserved, never touched
 */
#define FLASH_PAGE_BYTES          2048UL
#define FLASH_BANK2_BASE          0x08040000UL
#define FLASH_BANK2_ADDRESS(page) (FLASH_BANK2_BASE + (unsigned long)(page) * FLASH_PAGE_BYTES)

#define FLASH_ARM_PAGE            114U
#define FLASH_POSITION_PAGE       116U
#define FLASH_PARAMETER_PAGE      118U
#define FLASH_CALIBRATION_PAGE    120U
#define FLASH_ARM_BASE            FLASH_BANK2_ADDRESS(FLASH_ARM_PAGE)
#define FLASH_POSITION_BASE       FLASH_BANK2_ADDRESS(FLASH_POSITION_PAGE)
#define FLASH_PARAMETER_BASE      FLASH_BANK2_ADDRESS(FLASH_PARAMETER_PAGE)
#define FLASH_CALIBRATION_BASE    FLASH_BANK2_ADDRESS(FLASH_CALIBRATION_PAGE)
#define FLASH_STORAGE_FIRST_PAGE  FLASH_ARM_PAGE
#define FLASH_STORAGE_LAST_PAGE   (FLASH_CALIBRATION_PAGE + 1U)

#define FLASH_RESERVED_FIRST_PAGE 122U
#define FLASH_RESERVED_BASE       0x0807D000UL
#define FLASH_RESERVED_END        0x08080000UL

_Static_assert(FLASH_ARM_BASE == 0x08079000UL, "arm pages");
_Static_assert(FLASH_ARM_PAGE + 1U < FLASH_POSITION_PAGE, "arm pages before position pages");
_Static_assert(FLASH_POSITION_BASE == 0x0807A000UL, "position pages");
_Static_assert(FLASH_PARAMETER_BASE == 0x0807B000UL, "parameter pages");
_Static_assert(FLASH_CALIBRATION_BASE == 0x0807C000UL, "calibration pages");
_Static_assert(FLASH_BANK2_ADDRESS(FLASH_RESERVED_FIRST_PAGE) == FLASH_RESERVED_BASE,
               "reserved page numbering");
_Static_assert(FLASH_STORAGE_LAST_PAGE < FLASH_RESERVED_FIRST_PAGE,
               "storage must not overlap the reserved robot_joint3 pages");

#endif

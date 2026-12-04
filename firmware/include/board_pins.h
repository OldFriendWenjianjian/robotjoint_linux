#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/* CP2624 V02 schematic: MCU_FDCAN_EN (PA3) -> R54 1k -> TJA1044 STB.
 * PB10 (MCU_INT) stays reserved for the TIM1_BKIN comparator input. */
#define BOARD_CAN_STB_GPIO GPIOA
#define BOARD_CAN_STB_PIN 3U

#endif

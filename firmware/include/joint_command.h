#ifndef JOINT_COMMAND_H
#define JOINT_COMMAND_H
/* Text command parser shared by H1 (USART1), RS485 and CAN object 0x2020.
 * Pure C: no MCU headers, unit-tested on the PC (tests/test_command.c). */
#include <stdbool.h>
#include <stdint.h>
#include "motor_control.h"

#define JOINT_COMMAND_LINE_MAX     64U
#define JOINT_COMMAND_SPEED_MIN_RPM 10
#define JOINT_COMMAND_SPEED_MAX_RPM MOTOR_SPEED_ABSOLUTE_LIMIT_RPM

typedef enum
{
    CMD_NONE = 0,
    CMD_START,
    CMD_STOP,
    CMD_SPEED,
    CMD_POSITION,
    CMD_MOVE,
    CMD_HOLD,
    CMD_ZERO_POSITION,
    CMD_PERFORMANCE,
    CMD_CURRENT_CONFIG,
    CMD_CAL_SAVE,
    CMD_CAL_LOAD,
    CMD_CAL_CLEAR,
    CMD_TUNE,
    CMD_HOLD_CONFIG,
    CMD_POSITION_VELOCITY,
    CMD_POSITION_LIMIT,
    CMD_PING,
    CMD_MOTOR,
    CMD_VLIM,
    CMD_START_MODULATION,
    CMD_INFO,
    CMD_CPU_FAULT,
    CMD_TELEM,
    CMD_PARAMS,
    CMD_PARAM_SAVE,
    CMD_PARAM_LOAD,
    CMD_PARAM_DEFAULT,
    CMD_PROFILE_SAVE,
    CMD_HELP,
    CMD_RESET,
    CMD_CAN_ID,
    CMD_CAN_RESET,
    CMD_ARM_LOAD,     /* ARMLOAD g mm */
    CMD_ARM_CAL,      /* ARMCAL */
    CMD_ARM_MOVE,     /* ARM mdeg */
    CMD_ARM_HOLD,     /* ARMHOLD */
    CMD_ARM_CONFIG,   /* ARMCFG vmax acc dec cur [down [dump]] / RESET */
    CMD_ARM_LOG,      /* ARMLOG */
    CMD_ARM_FORGET,   /* ARMFORGET */
    CMD_ARM_SWING,    /* ARMSWING a b (mdeg) */
    CMD_ARM_BACKLASH, /* ARMBL */
    CMD_ARM_BL_LOG,   /* ARMBLLOG */
    CMD_IFSPEED,      /* IFSPEED rpm: encoder-free speed */
    CMD_INVALID
} joint_command_type_t;

typedef struct
{
    joint_command_type_t type;
    int32_t speed_mrpm;          /* SPEED / START */
    int32_t value;               /* POSITION, MOVE, PERF, PVEL, LIMIT min, CANID, ARMSWING a */
    int32_t value_max;           /* LIMIT max, ARMSWING b */
    uint16_t voltage_limit_permille;
    uint16_t startup_modulation_permille;
    motor_type_t motor_type;
    motor_current_config_t current_config;
    motor_loop_config_t loop_config;
    motor_position_hold_config_t hold_config;
    arm_config_t arm_config;
    bool has_speed;              /* START rpm given; LIMIT on (true) / OFF (false) */
    bool use_defaults;           /* HOLDCFG / CURRENT RESET: caller fills the model default */
} joint_command_t;

/* Parses one line in place (the verb is upper-cased). Unknown or malformed
 * input returns CMD_INVALID; never partially accepts an argument. */
joint_command_t joint_command_parse(char *line);
/* Commands that only read state and never change it. */
bool joint_command_is_query(joint_command_type_t type);
/* Commands that may start or change motion (blocked while CAN owns control). */
bool joint_command_is_motion(joint_command_type_t type);
/* ARMCAL, ARM, ARMHOLD, ARMSWING and ARMBL (also motion commands). */
bool joint_command_is_arm_motion(joint_command_type_t type);
/* Motion that runs outside CiA 402 and may come over 0x2020: the arm
 * commands and IFSPEED. */
bool joint_command_is_local_motion(joint_command_type_t type);
/* CAN object 0x2020 accepts queries, parameters, the swing-arm commands and
 * IFSPEED (that motion only while CiA 402 does not own control, checked by the
 * caller). NULL when the command may run, otherwise the reply line. */
const char *joint_command_can_text_error(joint_command_type_t type);

#endif

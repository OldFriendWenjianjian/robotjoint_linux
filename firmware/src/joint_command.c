#include "joint_command.h"
#include <stddef.h>

static bool text_equals(const char *left, const char *right)
{
    while ((*left != '\0') && (*right != '\0')) {
        if (*left != *right) {
            return false;
        }
        ++left;
        ++right;
    }
    return (*left == '\0') && (*right == '\0');
}

/* Optional sign, decimal digits only, magnitude <= limit, nothing trailing. */
static bool parse_signed(const char *text, uint32_t limit, int32_t *out)
{
    uint32_t value = 0U;
    bool has_digit = false;
    bool negative = false;

    if ((*text == '-') || (*text == '+')) {
        negative = (*text == '-');
        ++text;
    }
    while ((*text >= '0') && (*text <= '9')) {
        has_digit = true;
        uint32_t digit = (uint32_t)(*text - '0');
        if (value > (limit - digit) / 10U) {
            return false;
        }
        value = (value * 10U) + digit;
        ++text;
    }
    if (!has_digit || (*text != '\0')) {
        return false;
    }
    *out = negative ? -(int32_t)value : (int32_t)value;
    return true;
}

static bool parse_unsigned(const char *text, uint32_t minimum, uint32_t maximum,
                           uint16_t *out)
{
    int32_t value;
    if ((*text < '0') || (*text > '9') || !parse_signed(text, maximum, &value) ||
        (uint32_t)value < minimum) {
        return false;
    }
    *out = (uint16_t)value;
    return true;
}

static bool parse_speed_rpm(const char *text, int32_t *speed_mrpm)
{
    int32_t rpm;
    if (!parse_signed(text, JOINT_COMMAND_SPEED_MAX_RPM, &rpm) ||
        ((rpm != 0) && (rpm < JOINT_COMMAND_SPEED_MIN_RPM) &&
         (rpm > -JOINT_COMMAND_SPEED_MIN_RPM))) {
        return false;
    }
    *speed_mrpm = rpm * 1000;
    return true;
}

static bool parse_position_counts(const char *text, int32_t *position_counts)
{
    return parse_signed(text, (uint32_t)MOTOR_POSITION_TARGET_LIMIT_COUNTS, position_counts);
}

/* Exactly count space-separated unsigned values, each <= maximum. */
static bool parse_unsigned_list(const char *text, uint16_t *values, unsigned count,
                                uint32_t maximum)
{
    for (unsigned i = 0U; i < count; ++i) {
        if ((*text < '0') || (*text > '9')) { return false; }
        uint32_t value = 0U;
        while ((*text >= '0') && (*text <= '9')) {
            uint32_t digit = (uint32_t)(*text++ - '0');
            if (value > (maximum - digit) / 10U) { return false; }
            value = value * 10U + digit;
        }
        values[i] = (uint16_t)value;
        if (i + 1U < count) {
            if (*text != ' ') { return false; }
            while (*text == ' ') { ++text; }
        } else if (*text != '\0') {
            return false;
        }
    }
    return true;
}

static bool parse_loop_config(const char *text, motor_loop_config_t *config)
{
    if (text_equals(text, "RESET")) {
        *config = (motor_loop_config_t)MOTOR_LOOP_CONFIG_DEFAULT;
        return true;
    }
    uint16_t values[4];
    if (!parse_unsigned_list(text, values, 4U, 60000U)) { return false; }
    *config = (motor_loop_config_t){values[0], values[1], values[2], values[3]};
    return motor_loop_config_valid(config);
}

static bool parse_hold_config(const char *text, motor_position_hold_config_t *config,
                              bool *use_defaults)
{
    if (text_equals(text, "RESET")) {
        *use_defaults = true;
        *config = (motor_position_hold_config_t)MOTOR_POSITION_HOLD_DEFAULT;
        return true;
    }
    uint16_t values[3];
    if (!parse_unsigned_list(text, values, 3U, 50000U)) { return false; }
    *config = (motor_position_hold_config_t){values[0], values[1], values[2]};
    return motor_position_hold_config_valid(config);
}

static bool parse_current_config(const char *text, motor_current_config_t *config, bool *defaults)
{
    *defaults = false;
    if (text_equals(text, "RESET")) {
        *config = (motor_current_config_t)MOTOR_CURRENT_CONFIG_DEFAULT;
        *defaults = true; /* the caller fills the motor's default */
        return true;
    }
    uint16_t v[6];
    if (!parse_unsigned_list(text, v, 6U, 60000U)) { return false; }
    *config = (motor_current_config_t){v[0], v[1], v[2], v[3], v[4], v[5]};
    return motor_current_config_valid(config);
}

static bool parse_arm_config(const char *text, arm_config_t *config)
{
    if (text_equals(text, "RESET")) {
        *config = (arm_config_t)ARM_CONFIG_DEFAULT;
        return true;
    }
    uint16_t v[6];
    if (parse_unsigned_list(text, v, 6U, 60000U)) {
        *config = (arm_config_t){v[0], v[1], v[2], v[3], v[4], v[5]};
    } else if (parse_unsigned_list(text, v, 5U, 60000U)) {
        *config = (arm_config_t){v[0], v[1], v[2], v[3], v[4], 0U};
    } else if (parse_unsigned_list(text, v, 4U, 60000U)) {
        /* Without a descent limit the arm goes down as fast as it goes up
         * (the controller still keeps the regeneration inside what it burns). */
        *config = (arm_config_t){v[0], v[1], v[2], v[3], v[0], 0U};
    } else {
        return false;
    }
    return arm_config_valid(config);
}

/* "g mm": two non-negative integers within the ARM.md ranges. */
static bool parse_arm_load(char *argument, joint_command_t *command)
{
    char *second = argument;
    while ((*second != '\0') && (*second != ' ')) { ++second; }
    if (*second == '\0') { return false; }
    *second++ = '\0';
    while (*second == ' ') { ++second; }
    return (*argument >= '0' && *argument <= '9') && (*second >= '0' && *second <= '9') &&
        parse_signed(argument, (uint32_t)ARM_LOAD_G_MAX, &command->value) &&
        parse_signed(second, (uint32_t)ARM_LOAD_MM_MAX, &command->value_max);
}

/* "a b": two signed millidegree angles within the arm's target range. */
static bool parse_arm_swing(char *argument, joint_command_t *command)
{
    char *second = argument;
    while ((*second != '\0') && (*second != ' ')) { ++second; }
    if (*second == '\0') { return false; }
    *second++ = '\0';
    while (*second == ' ') { ++second; }
    return parse_signed(argument, (uint32_t)ARM_TARGET_LIMIT_MDEG, &command->value) &&
        parse_signed(second, (uint32_t)ARM_TARGET_LIMIT_MDEG, &command->value_max);
}

static bool parse_limit(char *argument, joint_command_t *command)
{
    if (text_equals(argument, "OFF")) {
        command->has_speed = false;
        return true;
    }
    char *second = argument;
    while ((*second != '\0') && (*second != ' ')) { ++second; }
    if (*second == '\0') { return false; }
    *second++ = '\0';
    while (*second == ' ') { ++second; }
    if (!parse_position_counts(argument, &command->value) ||
        !parse_position_counts(second, &command->value_max) ||
        (command->value >= command->value_max)) {
        return false;
    }
    command->has_speed = true;
    return true;
}

joint_command_t joint_command_parse(char *line)
{
    joint_command_t command = {.type = CMD_INVALID, .motor_type = MOTOR_TYPE_68_6};
    char *cursor = line;

    while (*cursor == ' ') { ++cursor; }
    char *name = cursor;
    while ((*cursor != '\0') && (*cursor != ' ')) {
        if ((*cursor >= 'a') && (*cursor <= 'z')) {
            *cursor = (char)(*cursor - ('a' - 'A'));
        }
        ++cursor;
    }
    if (*cursor == ' ') { *cursor++ = '\0'; }
    while (*cursor == ' ') { ++cursor; }
    char *argument = cursor;
    char *end = argument;
    while (*end != '\0') { ++end; }
    while ((end > argument) && (end[-1] == ' ')) { *--end = '\0'; }
    const bool bare = (*argument == '\0');

    if (text_equals(name, "START")) {
        command.type = CMD_START;
        if (!bare) {
            command.has_speed = parse_speed_rpm(argument, &command.speed_mrpm);
            if (!command.has_speed) { command.type = CMD_INVALID; }
        }
    } else if (text_equals(name, "STOP") && bare) {
        command.type = CMD_STOP;
    } else if (text_equals(name, "SPEED")) {
        command.has_speed = parse_speed_rpm(argument, &command.speed_mrpm);
        command.type = command.has_speed ? CMD_SPEED : CMD_INVALID;
    } else if (text_equals(name, "IFSPEED")) {
        command.has_speed = parse_speed_rpm(argument, &command.speed_mrpm);
        command.type = command.has_speed ? CMD_IFSPEED : CMD_INVALID;
    } else if (text_equals(name, "POSITION")) {
        command.type = parse_position_counts(argument, &command.value) ?
            CMD_POSITION : CMD_INVALID;
    } else if (text_equals(name, "MOVE")) {
        command.type = parse_position_counts(argument, &command.value) ?
            CMD_MOVE : CMD_INVALID;
    } else if (text_equals(name, "PING") && bare) {
        command.type = CMD_PING;
    } else if (text_equals(name, "HOLD") && bare) {
        command.type = CMD_HOLD;
    } else if (text_equals(name, "ZEROPOS") && bare) {
        command.type = CMD_ZERO_POSITION;
    } else if (text_equals(name, "PERF")) {
        if (text_equals(argument, "0") || text_equals(argument, "1")) {
            command.type = CMD_PERFORMANCE;
            command.value = argument[0] - '0';
        }
    } else if (text_equals(name, "CURRENT")) {
        if (parse_current_config(argument, &command.current_config, &command.use_defaults)) {
            command.type = CMD_CURRENT_CONFIG;
        }
    } else if (text_equals(name, "CALSAVE") && bare) {
        command.type = CMD_CAL_SAVE;
    } else if (text_equals(name, "CALLOAD") && bare) {
        command.type = CMD_CAL_LOAD;
    } else if (text_equals(name, "CALCLEAR") && bare) {
        command.type = CMD_CAL_CLEAR;
    } else if (text_equals(name, "HOLDCFG")) {
        if (parse_hold_config(argument, &command.hold_config, &command.use_defaults)) {
            command.type = CMD_HOLD_CONFIG;
        }
    } else if (text_equals(name, "TUNE")) {
        if (parse_loop_config(argument, &command.loop_config)) {
            command.type = CMD_TUNE;
        }
    } else if (text_equals(name, "PVEL")) {
        if (parse_position_counts(argument, &command.value) &&
            (command.value >= 1) && (command.value <= MOTOR_SPEED_ABSOLUTE_LIMIT_RPM)) {
            command.type = CMD_POSITION_VELOCITY;
        }
    } else if (text_equals(name, "LIMIT")) {
        if (parse_limit(argument, &command)) {
            command.type = CMD_POSITION_LIMIT;
        }
    } else if (text_equals(name, "MOTOR")) {
        /* Exactly one profile ID: no signs, decimals or extra arguments. */
        if ((argument[0] >= '1') && (argument[0] <= '4') && (argument[1] == '\0')) {
            command.type = CMD_MOTOR;
            command.motor_type = (motor_type_t)(argument[0] - '0');
        }
    } else if (text_equals(name, "VLIM")) {
        if (parse_unsigned(argument, MOTOR_VOLTAGE_LIMIT_MIN_PERMILLE,
                           MOTOR_VOLTAGE_LIMIT_MAX_PERMILLE,
                           &command.voltage_limit_permille)) {
            command.type = CMD_VLIM;
        }
    } else if (text_equals(name, "STARTMOD")) {
        if (parse_unsigned(argument, MOTOR_SPEED_START_MOD_MIN_PERMILLE,
                           MOTOR_SPEED_START_MOD_MAX_PERMILLE,
                           &command.startup_modulation_permille)) {
            command.type = CMD_START_MODULATION;
        }
    } else if (text_equals(name, "INFO") && bare) {
        command.type = CMD_INFO;
    } else if (text_equals(name, "TELEM") && bare) {
        command.type = CMD_TELEM;
    } else if (text_equals(name, "CPUFAULT") && bare) {
        command.type = CMD_CPU_FAULT;
    } else if (text_equals(name, "PARAMS") && bare) {
        command.type = CMD_PARAMS;
    } else if (text_equals(name, "PROFILESAVE") && bare) {
        command.type = CMD_PROFILE_SAVE;
    } else if (text_equals(name, "PARAMSAVE") && bare) {
        command.type = CMD_PARAM_SAVE;
    } else if (text_equals(name, "PARAMLOAD") && bare) {
        command.type = CMD_PARAM_LOAD;
    } else if (text_equals(name, "PARAMDEFAULT") && bare) {
        command.type = CMD_PARAM_DEFAULT;
    } else if (text_equals(name, "HELP") && bare) {
        command.type = CMD_HELP;
    } else if (text_equals(name, "RESET") && bare) {
        command.type = CMD_RESET;
    } else if (text_equals(name, "CANID")) {
        if (parse_position_counts(argument, &command.value) &&
            (command.value >= 1) && (command.value <= 127)) {
            command.type = CMD_CAN_ID;
        }
    } else if (text_equals(name, "CANRESET") && bare) {
        command.type = CMD_CAN_RESET;
    } else if (text_equals(name, "ARMLOAD")) {
        if (parse_arm_load(argument, &command)) { command.type = CMD_ARM_LOAD; }
    } else if (text_equals(name, "ARMCAL") && bare) {
        command.type = CMD_ARM_CAL;
    } else if (text_equals(name, "ARM")) {
        if (parse_signed(argument, (uint32_t)ARM_TARGET_LIMIT_MDEG, &command.value)) {
            command.type = CMD_ARM_MOVE;
        }
    } else if (text_equals(name, "ARMHOLD") && bare) {
        command.type = CMD_ARM_HOLD;
    } else if (text_equals(name, "ARMSWING")) {
        if (parse_arm_swing(argument, &command)) { command.type = CMD_ARM_SWING; }
    } else if (text_equals(name, "ARMCFG")) {
        if (parse_arm_config(argument, &command.arm_config)) { command.type = CMD_ARM_CONFIG; }
    } else if (text_equals(name, "ARMLOG") && bare) {
        command.type = CMD_ARM_LOG;
    } else if (text_equals(name, "ARMBL") && bare) {
        command.type = CMD_ARM_BACKLASH;
    } else if (text_equals(name, "ARMBLLOG") && bare) {
        command.type = CMD_ARM_BL_LOG;
    } else if (text_equals(name, "ARMFORGET") && bare) {
        command.type = CMD_ARM_FORGET;
    }
    return command;
}

bool joint_command_is_query(joint_command_type_t type)
{
    return type == CMD_INFO || type == CMD_TELEM || type == CMD_PARAMS ||
           type == CMD_CPU_FAULT || type == CMD_PING || type == CMD_HELP ||
           type == CMD_ARM_LOG || type == CMD_ARM_BL_LOG;
}

bool joint_command_is_arm_motion(joint_command_type_t type)
{
    return type == CMD_ARM_CAL || type == CMD_ARM_MOVE || type == CMD_ARM_HOLD || type == CMD_ARM_SWING ||
           type == CMD_ARM_BACKLASH;
}

bool joint_command_is_motion(joint_command_type_t type)
{
    return type == CMD_START || type == CMD_SPEED || type == CMD_POSITION ||
           type == CMD_MOVE || type == CMD_HOLD || joint_command_is_local_motion(type);
}

bool joint_command_is_local_motion(joint_command_type_t type)
{
    return type == CMD_IFSPEED || joint_command_is_arm_motion(type);
}

const char *joint_command_can_text_error(joint_command_type_t type)
{
    if (joint_command_is_motion(type) && !joint_command_is_local_motion(type)) {
        return "ERR USE CIA402\r\n";
    }
    /* CANID / CANRESET would restart the CAN stack under its own reply. */
    if (type == CMD_CAN_ID || type == CMD_CAN_RESET) { return "ERR NOT SUPPORTED OVER CAN\r\n"; }
    return NULL;
}

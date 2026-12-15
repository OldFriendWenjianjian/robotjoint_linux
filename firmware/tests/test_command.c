/* Text command parser shared by H1, RS485 and CAN object 0x2020. */
#include "test.h"
#include "joint_command.h"
#include <string.h>

static joint_command_t parse(const char *text)
{
    char line[JOINT_COMMAND_LINE_MAX + 16U];
    strncpy(line, text, sizeof(line) - 1U);
    line[sizeof(line) - 1U] = '\0';
    return joint_command_parse(line);
}

static void check_type(const char *text, joint_command_type_t type)
{
    joint_command_t c = parse(text);
    if (c.type != type) { fprintf(stderr, "  input \"%s\"\n", text); }
    CHECK_EQ(c.type, type);
}

static void test_host_commands(void)
{
    joint_command_t c;
    c = parse("MOTOR 3");
    CHECK_EQ(c.type, CMD_MOTOR); CHECK_EQ(c.motor_type, MOTOR_TYPE_68_6);
    c = parse("motor 1");
    CHECK_EQ(c.type, CMD_MOTOR); CHECK_EQ(c.motor_type, MOTOR_TYPE_100_6);
    check_type("MOTOR 0", CMD_INVALID);
    check_type("MOTOR 5", CMD_INVALID);
    check_type("MOTOR +3", CMD_INVALID);
    check_type("MOTOR 3 1", CMD_INVALID);
    check_type("MOTOR", CMD_INVALID);

    c = parse("SPEED 100");
    CHECK_EQ(c.type, CMD_SPEED); CHECK_EQ(c.speed_mrpm, 100000); CHECK(c.has_speed);
    c = parse("SPEED -3570");
    CHECK_EQ(c.type, CMD_SPEED); CHECK_EQ(c.speed_mrpm, -3570000);
    c = parse("SPEED 0");
    CHECK_EQ(c.type, CMD_SPEED); CHECK_EQ(c.speed_mrpm, 0);
    check_type("SPEED 9", CMD_INVALID);
    check_type("SPEED -9", CMD_INVALID);
    check_type("SPEED 3571", CMD_INVALID);
    check_type("SPEED 12a", CMD_INVALID);
    check_type("SPEED 99999999999", CMD_INVALID);
    check_type("SPEED", CMD_INVALID);
    c = parse("IFSPEED 100");
    CHECK_EQ(c.type, CMD_IFSPEED); CHECK_EQ(c.speed_mrpm, 100000); CHECK(c.has_speed);
    c = parse("ifspeed -250");
    CHECK_EQ(c.type, CMD_IFSPEED); CHECK_EQ(c.speed_mrpm, -250000);
    c = parse("IFSPEED 0");
    CHECK_EQ(c.type, CMD_IFSPEED); CHECK_EQ(c.speed_mrpm, 0);
    check_type("IFSPEED 9", CMD_INVALID);
    check_type("IFSPEED", CMD_INVALID);
    check_type("IFSPEED 1x", CMD_INVALID);
    CHECK(joint_command_is_motion(CMD_IFSPEED));
    CHECK(joint_command_is_local_motion(CMD_IFSPEED));
    CHECK(!joint_command_is_arm_motion(CMD_IFSPEED));
    CHECK(!joint_command_is_local_motion(CMD_SPEED));

    c = parse("POSITION -1000000000");
    CHECK_EQ(c.type, CMD_POSITION); CHECK_EQ(c.value, -1000000000);
    check_type("POSITION 1000000001", CMD_INVALID);
    check_type("POSITION", CMD_INVALID);
    c = parse("MOVE 16384");
    CHECK_EQ(c.type, CMD_MOVE); CHECK_EQ(c.value, 16384);
    check_type("HOLD", CMD_HOLD);
    check_type("HOLD 1", CMD_INVALID);
    check_type("ZEROPOS", CMD_ZERO_POSITION);
    check_type("RESET", CMD_RESET);
    check_type("STOP", CMD_STOP);
    check_type("STOP NOW", CMD_INVALID);

    c = parse("PERF 1");
    CHECK_EQ(c.type, CMD_PERFORMANCE); CHECK_EQ(c.value, 1);
    c = parse("PERF 0");
    CHECK_EQ(c.type, CMD_PERFORMANCE); CHECK_EQ(c.value, 0);
    check_type("PERF 2", CMD_INVALID);

    c = parse("TUNE 2500 5000 40 20");
    CHECK_EQ(c.type, CMD_TUNE);
    CHECK_EQ(c.loop_config.speed_kp, 2500); CHECK_EQ(c.loop_config.speed_ki, 5000);
    CHECK_EQ(c.loop_config.position_kp, 40); CHECK_EQ(c.loop_config.speed_window_ms, 20);
    check_type("TUNE 5000 10000 55 40", CMD_TUNE);
    check_type("TUNE 500 0 4 10", CMD_TUNE);
    check_type("TUNE 499 5000 40 20", CMD_INVALID);
    check_type("TUNE 5001 5000 40 20", CMD_INVALID);
    check_type("TUNE 2500 10001 40 20", CMD_INVALID);
    check_type("TUNE 2500 5000 3 20", CMD_INVALID);
    check_type("TUNE 2500 5000 56 20", CMD_INVALID);
    check_type("TUNE 2500 5000 40 30", CMD_INVALID);
    check_type("TUNE 2500 5000 40", CMD_INVALID);
    check_type("TUNE 2500 5000 40 20 1", CMD_INVALID);
    c = parse("TUNE RESET");
    CHECK_EQ(c.type, CMD_TUNE); CHECK_EQ(c.loop_config.speed_kp, 2500);

    c = parse("CURRENT 800 1200 500 2000 5000 4000");
    CHECK_EQ(c.type, CMD_CURRENT_CONFIG);
    CHECK_EQ(c.current_config.continuous_ma, 800); CHECK_EQ(c.current_config.peak_ma, 1200);
    CHECK_EQ(c.current_config.peak_ms, 500); CHECK_EQ(c.current_config.recovery_ms, 2000);
    CHECK_EQ(c.current_config.rise_ma_s, 5000); CHECK_EQ(c.current_config.fall_ma_s, 4000);
    check_type("CURRENT 200 2000 1000 10000 20000 100", CMD_CURRENT_CONFIG);
    check_type("CURRENT 199 800 0 2000 5000 5000", CMD_INVALID);
    check_type("CURRENT 800 700 0 2000 5000 5000", CMD_INVALID);
    check_type("CURRENT 4000 4000 0 2000 5000 5000", CMD_CURRENT_CONFIG);
    check_type("CURRENT 40000 40000 0 2000 5000 5000", CMD_CURRENT_CONFIG); /* the motor check comes later */
    check_type("CURRENT 800 40001 0 2000 5000 5000", CMD_INVALID);
    check_type("CURRENT 800 800 1001 2000 5000 5000", CMD_INVALID);
    check_type("CURRENT 800 800 0 499 5000 5000", CMD_INVALID);
    check_type("CURRENT 800 800 0 2000 5050 5000", CMD_INVALID);
    check_type("CURRENT 800 800 0 2000 20100 5000", CMD_INVALID);
    check_type("CURRENT 800 800 0 2000 5000 50", CMD_INVALID);
    c = parse("CURRENT RESET"); /* the motor's default, filled in by the caller */
    CHECK_EQ(c.type, CMD_CURRENT_CONFIG); CHECK(c.use_defaults);
    c = parse("CURRENT 800 800 0 2000 5000 5000");
    CHECK_EQ(c.type, CMD_CURRENT_CONFIG); CHECK(!c.use_defaults);

    c = parse("PVEL 2500");
    CHECK_EQ(c.type, CMD_POSITION_VELOCITY); CHECK_EQ(c.value, 2500);
    check_type("PVEL 0", CMD_INVALID);
    check_type("PVEL 3571", CMD_INVALID);
    c = parse("VLIM 1350");
    CHECK_EQ(c.type, CMD_VLIM); CHECK_EQ(c.voltage_limit_permille, 1350);
    check_type("VLIM 20", CMD_VLIM);
    check_type("VLIM 19", CMD_INVALID);
    check_type("VLIM 1351", CMD_INVALID);
    check_type("VLIM -100", CMD_INVALID);
    c = parse("STARTMOD 40");
    CHECK_EQ(c.type, CMD_START_MODULATION); CHECK_EQ(c.startup_modulation_permille, 40);
    check_type("STARTMOD 200", CMD_START_MODULATION);
    check_type("STARTMOD 39", CMD_INVALID);
    check_type("STARTMOD 201", CMD_INVALID);

    c = parse("LIMIT -100 100");
    CHECK_EQ(c.type, CMD_POSITION_LIMIT); CHECK(c.has_speed);
    CHECK_EQ(c.value, -100); CHECK_EQ(c.value_max, 100);
    c = parse("LIMIT OFF");
    CHECK_EQ(c.type, CMD_POSITION_LIMIT); CHECK(!c.has_speed);
    check_type("LIMIT 100 -100", CMD_INVALID);
    check_type("LIMIT 5 5", CMD_INVALID);
    check_type("LIMIT 5", CMD_INVALID);

    c = parse("HOLDCFG 80 25 4000");
    CHECK_EQ(c.type, CMD_HOLD_CONFIG); CHECK(!c.use_defaults);
    CHECK_EQ(c.hold_config.stiffness_ma_degree, 80);
    c = parse("HOLDCFG RESET");
    CHECK_EQ(c.type, CMD_HOLD_CONFIG); CHECK(c.use_defaults);
    check_type("HOLDCFG 0 25 4000", CMD_INVALID);

    check_type("CALSAVE", CMD_CAL_SAVE);
    check_type("CALLOAD", CMD_CAL_LOAD);
    check_type("CALCLEAR", CMD_CAL_CLEAR);
    check_type("PARAMSAVE", CMD_PARAM_SAVE);
    check_type("PARAMLOAD", CMD_PARAM_LOAD);
    check_type("PARAMDEFAULT", CMD_PARAM_DEFAULT);
    check_type("PROFILESAVE", CMD_PROFILE_SAVE);
    check_type("PARAMSAVE 1", CMD_INVALID);

    c = parse("CANID 5");
    CHECK_EQ(c.type, CMD_CAN_ID); CHECK_EQ(c.value, 5);
    check_type("CANID 0", CMD_INVALID);
    check_type("CANID 128", CMD_INVALID);
    check_type("CANRESET", CMD_CAN_RESET);
}

static void test_queries_and_format(void)
{
    check_type("INFO", CMD_INFO);
    check_type("TELEM", CMD_TELEM);
    check_type("PARAMS", CMD_PARAMS);
    check_type("PING", CMD_PING);
    check_type("HELP", CMD_HELP);
    check_type("CPUFAULT", CMD_CPU_FAULT);
    check_type("TELEM 1", CMD_INVALID);
    check_type("", CMD_INVALID);
    check_type("   ", CMD_INVALID);
    check_type("FLY 1", CMD_INVALID);
    check_type("START", CMD_START);
    joint_command_t c = parse("START 200");
    CHECK_EQ(c.type, CMD_START); CHECK(c.has_speed); CHECK_EQ(c.speed_mrpm, 200000);
    check_type("START 5", CMD_INVALID);

    /* Spaces around and between arguments are tolerated. */
    c = parse("  speed   -250  ");
    CHECK_EQ(c.type, CMD_SPEED); CHECK_EQ(c.speed_mrpm, -250000);
    check_type("TUNE 2500  5000 40   20", CMD_TUNE);

    CHECK(joint_command_is_query(CMD_INFO));
    CHECK(joint_command_is_query(CMD_TELEM));
    CHECK(joint_command_is_query(CMD_PARAMS));
    CHECK(joint_command_is_query(CMD_PING));
    CHECK(!joint_command_is_query(CMD_STOP));
    CHECK(!joint_command_is_query(CMD_PARAM_SAVE));
    CHECK(joint_command_is_motion(CMD_SPEED));
    CHECK(joint_command_is_motion(CMD_POSITION));
    CHECK(joint_command_is_motion(CMD_MOVE));
    CHECK(joint_command_is_motion(CMD_HOLD));
    CHECK(joint_command_is_motion(CMD_START));
    CHECK(!joint_command_is_motion(CMD_STOP));
    CHECK(!joint_command_is_motion(CMD_MOTOR));
    CHECK(!joint_command_is_motion(CMD_TUNE));
}

static bool same(const char *a, const char *b) { return a && b && strcmp(a, b) == 0; }

/* CAN 0x2020: queries and parameters run, motion goes through CiA 402. */
static void test_can_text_filter(void)
{
    static const char *const motion[] = {"START", "START 200", "SPEED 100", "POSITION 1000",
                                         "MOVE -50", "HOLD"};
    for (unsigned i = 0; i < sizeof(motion) / sizeof(motion[0]); ++i) {
        CHECK(same(joint_command_can_text_error(parse(motion[i]).type), "ERR USE CIA402\r\n"));
    }
    CHECK(same(joint_command_can_text_error(CMD_CAN_ID), "ERR NOT SUPPORTED OVER CAN\r\n"));
    CHECK(same(joint_command_can_text_error(CMD_CAN_RESET), "ERR NOT SUPPORTED OVER CAN\r\n"));
    static const char *const allowed[] = {"INFO", "TELEM", "PARAMS", "PING", "HELP", "CPUFAULT",
                                          "STOP", "RESET", "MOTOR 2", "PVEL 100", "TUNE RESET",
                                          "LIMIT OFF", "PARAMSAVE", "CALCLEAR", "ZEROPOS", "PERF 1",
                                          "IFSPEED 100", "IFSPEED 0"};
    for (unsigned i = 0; i < sizeof(allowed) / sizeof(allowed[0]); ++i) {
        joint_command_type_t type = parse(allowed[i]).type;
        CHECK(type != CMD_INVALID);
        CHECK(joint_command_can_text_error(type) == NULL);
    }
}

void test_command(void)
{
    test_host_commands();
    test_queries_and_format();
    test_can_text_filter();
}

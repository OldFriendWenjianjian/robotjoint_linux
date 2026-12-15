#ifndef FOC_TEST_H
#define FOC_TEST_H
/* Minimal PC test harness: every CHECK counts, failures print file:line. */
#include <stdio.h>

extern int g_test_checks;
extern int g_test_failures;

#define CHECK(cond) do { \
    ++g_test_checks; \
    if (!(cond)) { \
        ++g_test_failures; \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_EQ(actual, expected) do { \
    long long check_a_ = (long long)(actual), check_e_ = (long long)(expected); \
    ++g_test_checks; \
    if (check_a_ != check_e_) { \
        ++g_test_failures; \
        fprintf(stderr, "%s:%d: CHECK_EQ failed: %s = %lld, expected %lld\n", \
                __FILE__, __LINE__, #actual, check_a_, check_e_); \
    } \
} while (0)

void test_rs485(void);
void test_canopen(void);
void test_command(void);
void test_storage(void);
void test_motor_model(void);
void test_arm(void);
void test_fdcan(void);

#endif

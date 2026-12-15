#include "test.h"

int g_test_checks;
int g_test_failures;

static void run(const char *name, void (*suite)(void))
{
    int failures = g_test_failures, checks = g_test_checks;
    suite();
    printf("%-12s %4d checks  %s\n", name, g_test_checks - checks,
           g_test_failures == failures ? "PASS" : "FAIL");
}

int main(void)
{
    run("rs485", test_rs485);
    run("canopen", test_canopen);
    run("command", test_command);
    run("storage", test_storage);
    run("motor_model", test_motor_model);
    run("arm", test_arm);
    run("fdcan", test_fdcan);
    printf("TOTAL %d checks, %d failures\n", g_test_checks, g_test_failures);
    return g_test_failures ? 1 : 0;
}

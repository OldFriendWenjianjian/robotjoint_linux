#include "cpu_fault.h"
#include "joint_can.h"
#include "stm32g473xx.h"

extern volatile uint32_t g_milliseconds;
__attribute__((section(".noinit.cpu_fault"), aligned(8), used))
volatile cpu_fault_record_t g_cpu_fault_record;
__attribute__((section(".noinit.cpu_fault_stack"), aligned(8), used))
uint32_t g_cpu_fault_stack[128];
static bool valid_record, pending_fault;

void cpu_fault_boot(void)
{
    valid_record = cpu_fault_record_valid(&g_cpu_fault_record);
    pending_fault = cpu_fault_record_pending(&g_cpu_fault_record, JOINT_CAN_SOFTWARE_VERSION);
}
bool cpu_fault_valid(void) { return valid_record; }
bool cpu_fault_pending(void) { return pending_fault; }
uint32_t cpu_fault_word(unsigned index)
{
    return valid_record && index < CPU_FAULT_WORDS ? g_cpu_fault_record.word[index] : 0U;
}
void cpu_fault_acknowledge(void)
{
    /* Only called by an explicit, stopped RESET command. Retain the evidence. */
    if (valid_record) {
        g_cpu_fault_record.word[CF_ACK] = CPU_FAULT_ACK;
        __DMB();
        g_cpu_fault_record.word[CF_ACK_INVERSE] = (uint32_t)~CPU_FAULT_ACK;
        __DSB();
    }
    /* Runtime latch is released only by the ensuing reset. */
}

__attribute__((noreturn, used, noinline))
void cpu_fault_capture(uint32_t sp, uint32_t exc_return, uint32_t original_bdtr,
                       uint32_t original_msp)
{
    volatile cpu_fault_record_t *r = &g_cpu_fault_record;
    r->word[CF_MAGIC] = 0;
    __DMB();
    for (unsigned i = 1; i < CPU_FAULT_WORDS; ++i) { r->word[i] = 0; }
    r->word[CF_FORMAT] = CPU_FAULT_FORMAT;
    r->word[CF_VERSION] = JOINT_CAN_SOFTWARE_VERSION;
    r->word[CF_EXCEPTION] = __get_IPSR();
    r->word[CF_EXC_RETURN] = exc_return;
    r->word[CF_SP] = sp;
    r->word[CF_BDTR] = original_bdtr;
    r->word[CF_CFSR] = SCB->CFSR;
    r->word[CF_HFSR] = SCB->HFSR;
    r->word[CF_DFSR] = SCB->DFSR;
    r->word[CF_AFSR] = SCB->AFSR;
    r->word[CF_MMFAR] = SCB->MMFAR;
    r->word[CF_BFAR] = SCB->BFAR;
    r->word[CF_SHCSR] = SCB->SHCSR;
    r->word[CF_ICSR] = SCB->ICSR;
    r->word[CF_VTOR] = SCB->VTOR;
    r->word[CF_CONTROL] = __get_CONTROL();
    r->word[CF_MSP] = original_msp;
    r->word[CF_PSP] = __get_PSP();
    r->word[CF_TICK] = g_milliseconds;
    r->word[CF_RESET_FLAGS] = RCC->CSR;
    r->word[CF_FLASH_SR] = FLASH->SR;
    r->word[CF_FLASH_ECCR] = FLASH->ECCR;
    r->word[CF_RCC_CR] = RCC->CR;
    r->word[CF_PWR_SR2] = PWR->SR2;
    uint32_t frame = cpu_fault_frame_address(sp, exc_return, r->word[CF_CFSR]);
    if (frame) {
        const volatile uint32_t *source = (const volatile uint32_t *)(uintptr_t)frame;
        for (unsigned i = 0; i < 8U; ++i) { r->word[CF_R0 + i] = source[i]; }
        /* An unreadable/corrupt xPSR must not become a plausible source address. */
        r->word[CF_FRAME_VALID] = (r->word[CF_XPSR] & (1UL << 24)) != 0U;
        unsigned n = (0x2001FC00UL - frame) / 4U;
        if (n > CF_CHECKSUM - CF_STACK_FIRST) { n = CF_CHECKSUM - CF_STACK_FIRST; }
        for (unsigned i = 0; i < n; ++i) { r->word[CF_STACK_FIRST + i] = source[i]; }
        r->word[CF_STACK_WORDS] = n;
    }
    for (unsigned i = 0; i < 8U; ++i) { r->word[CF_R4+i] = g_cpu_fault_stack[120U+i]; }
    r->word[CF_CHECKSUM] = cpu_fault_checksum(r);
    __DMB();
    r->word[CF_MAGIC] = CPU_FAULT_MAGIC;
    __DSB();
    /* PWM is already off. Reset without relying on SysTick, CAN or watchdog feeds. */
    NVIC_SystemReset();
    for (;;) { __NOP(); }
}

/* No prologue and no use of the possibly corrupt application stack. Disable
 * PWM before any stack access, switch to reserved SRAM, never exception-return.
 * All four entries share the same path; IPSR identifies the original exception. */
__attribute__((naked, noreturn)) void HardFault_Handler(void)
{
    __asm volatile(
        "cpsid i\n"
        "ldr r2, =0x40012c44\n"
        "ldr r3, [r2]\n"
        "bic r12, r3, #0x8000\n"
        "str r12, [r2]\n"
        "dsb\n"
        "tst lr, #4\n"
        "ite eq\n"
        "mrseq r0, msp\n"
        "mrsne r0, psp\n"
        "mov r1, lr\n"
        "mov r2, r3\n"
        "mrs r3, msp\n"
        "ldr r12, =g_cpu_fault_stack\n"
        "add r12, r12, #480\n"
        "stmia r12, {r4-r11}\n"
        "msr msp, r12\n"
        "isb\n"
        "b cpu_fault_capture\n");
}
void MemManage_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
void BusFault_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));
void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler"), noreturn));

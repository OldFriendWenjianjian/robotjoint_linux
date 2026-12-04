#ifndef CPU_FAULT_H
#define CPU_FAULT_H
#include <stdbool.h>
#include <stdint.h>

/* Retained SRAM only. No flash writes from exception context. */
#define CPU_FAULT_WORDS 96U
#define CPU_FAULT_MAGIC 0x31464A43UL
#define CPU_FAULT_FORMAT 2U
#define CPU_FAULT_ACK 0x41434B31UL
enum {
    CF_MAGIC, CF_FORMAT, CF_VERSION, CF_EXCEPTION, CF_EXC_RETURN, CF_SP,
    CF_FRAME_VALID, CF_BDTR, CF_CFSR, CF_HFSR, CF_DFSR, CF_AFSR,
    CF_MMFAR, CF_BFAR, CF_SHCSR, CF_ICSR, CF_VTOR, CF_CONTROL,
    CF_MSP, CF_PSP, CF_TICK, CF_RESET_FLAGS, CF_FLASH_SR, CF_FLASH_ECCR,
    CF_RCC_CR, CF_PWR_SR2, CF_R0, CF_R1, CF_R2, CF_R3, CF_R12, CF_LR,
    CF_PC, CF_XPSR, CF_STACK_WORDS, CF_R4, CF_R5, CF_R6, CF_R7,
    CF_R8, CF_R9, CF_R10, CF_R11, CF_STACK_FIRST,
    CF_CHECKSUM = 91, CF_ACK = 92, CF_ACK_INVERSE = 93
};
typedef struct { uint32_t word[CPU_FAULT_WORDS]; } cpu_fault_record_t;

uint32_t cpu_fault_checksum(const volatile cpu_fault_record_t *record);
bool cpu_fault_record_valid(const volatile cpu_fault_record_t *record);
bool cpu_fault_record_pending(const volatile cpu_fault_record_t *record, uint32_t version);
/* Return zero if exception stacking failed or the frame cannot be read safely. */
uint32_t cpu_fault_frame_address(uint32_t sp, uint32_t exc_return, uint32_t cfsr);
void cpu_fault_boot(void);
bool cpu_fault_valid(void);
bool cpu_fault_pending(void);
uint32_t cpu_fault_word(unsigned index);
void cpu_fault_acknowledge(void);
#endif

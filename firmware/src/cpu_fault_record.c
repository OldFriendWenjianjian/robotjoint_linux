#include "cpu_fault.h"

uint32_t cpu_fault_checksum(const volatile cpu_fault_record_t *record)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (unsigned i = CF_FORMAT; i < CF_CHECKSUM; ++i) {
        uint32_t word = record->word[i];
        for (unsigned b = 0; b < 32U; ++b) {
            uint32_t bit = (crc ^ word) & 1U;
            crc = (crc >> 1) ^ (bit ? 0xEDB88320UL : 0U);
            word >>= 1;
        }
    }
    return ~crc;
}

bool cpu_fault_record_valid(const volatile cpu_fault_record_t *record)
{
    return record->word[CF_MAGIC] == CPU_FAULT_MAGIC &&
        record->word[CF_FORMAT] == CPU_FAULT_FORMAT &&
        record->word[CF_CHECKSUM] == cpu_fault_checksum(record);
}

bool cpu_fault_record_pending(const volatile cpu_fault_record_t *record, uint32_t version)
{
    return cpu_fault_record_valid(record) && record->word[CF_VERSION] == version &&
        !(record->word[CF_ACK] == CPU_FAULT_ACK &&
          record->word[CF_ACK_INVERSE] == (uint32_t)~CPU_FAULT_ACK);
}

uint32_t cpu_fault_frame_address(uint32_t sp, uint32_t exc_return, uint32_t cfsr)
{
    /* Cortex-M4 basic/FP frame, thread MSP/PSP or handler MSP. */
    if (exc_return != 0xFFFFFFF1UL && exc_return != 0xFFFFFFF9UL &&
        exc_return != 0xFFFFFFFDUL && exc_return != 0xFFFFFFE1UL &&
        exc_return != 0xFFFFFFE9UL && exc_return != 0xFFFFFFEDUL) { return 0; }
    /* Do not dereference a frame after stacking/unstacking/lazy FP errors. */
    if (cfsr & 0x00003838UL) { return 0; }
    /* ARMv7-M exception frame: core R0..xPSR is ALWAYS at SP+0..28.
     * S0..S15/FPSCR/reserved are ABOVE that basic frame at SP+32..100.
     * EXC_RETURN[4] changes total frame size, never the core-frame offset. */
    uint32_t frame_bytes = (exc_return & 16U) ? 32U : 104U;
    /* Last 1 KiB is reserved for the crash record and emergency stack. */
    if ((sp & 3U) || sp < 0x20000000UL || sp > 0x2001FC00UL - frame_bytes) {
        return 0;
    }
    return sp;
}

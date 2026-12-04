#include "calibration_store.h"
#include "parameter_store.h"
#include "position_store.h"
#include "arm_store.h"
#include "flash_layout.h"
#include "stm32g473xx.h"
#include <string.h>

/* STM32G473CE: 512 KiB, dual-bank only. Application stays below 0x08040000
 * (enforced by the linker script). Data pages live in bank 2 (flash_layout.h)
 * so the bank-1 ADC ISR and watchdog keep running. Never change option bytes. */
#define CAL_FLASH_BASE FLASH_CALIBRATION_BASE
#define PARAM_FLASH_BASE FLASH_PARAMETER_BASE
#define POSITION_FLASH_BASE FLASH_POSITION_BASE
#define CAL_PAGE_BYTES FLASH_PAGE_BYTES
#define CAL_FLASH_ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | \
    FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR)
static volatile bool reading_calibration, calibration_ecc_failed;

/* A brownout can leave an uncorrectable doubleword. Only a guarded bank-2
 * data read may recover from this NMI; code-bank faults remain fatal. */
void NMI_Handler(void)
{
    uint32_t ecc = FLASH->ECCR;
    if (reading_calibration && (ecc & FLASH_ECCR_ECCD2) &&
        !(ecc & (FLASH_ECCR_ECCD | FLASH_ECCR_SYSF_ECC)) &&
        !(RCC->CIFR & (RCC_CIFR_CSSF | RCC_CIFR_LSECSSF))) {
        calibration_ecc_failed = true;
        FLASH->ECCR |= FLASH_ECCR_ECCD2 | FLASH_ECCR_ECCC2;
        return;
    }
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    __disable_irq();
    for (;;) { __NOP(); } /* watchdog resets, then normal startup inhibits PWM */
}
static void invalidate_data_cache(void)
{
    uint32_t primask = __get_PRIMASK(), acr = FLASH->ACR;
    __disable_irq();
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->ACR = acr;
    __DSB(); __ISB();
    if (!primask) { __enable_irq(); }
}
static uint32_t suspend_write_cache(void)
{
    /* Match STM32G4 HAL_FLASH_Program/HAL_FLASHEx_Erase: Bank-1 code and
     * interrupts may keep running during Bank-2 writes, but the Flash data
     * cache must stay disabled for the ENTIRE busy interval. Invalidating
     * only afterwards cannot undo a bad literal/data read during a write. */
    uint32_t primask = __get_PRIMASK(), acr = FLASH->ACR;
    __disable_irq();
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    __DSB(); __ISB();
    if (!primask) { __enable_irq(); }
    return acr;
}
static void resume_write_cache(uint32_t acr, bool erased)
{
    /* On a timed-out operation leave the cache disabled. Do not alter Flash
     * programming controls or reset/re-enable caches while hardware is busy. */
    if (FLASH->SR & FLASH_SR_BSY) { return; }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t disabled = acr & ~FLASH_ACR_DCEN;
    uint32_t reset = FLASH_ACR_DCRST;
    if (erased && (acr & FLASH_ACR_ICEN)) {
        disabled &= ~FLASH_ACR_ICEN;
        reset |= FLASH_ACR_ICRST;
    }
    FLASH->ACR = disabled;
    FLASH->ACR = disabled | reset;
    FLASH->ACR = disabled;
    FLASH->ACR = acr;
    __DSB(); __ISB();
    if (!primask) { __enable_irq(); }
}
bool calibration_flash_supported(void)
{
    return *(volatile const uint16_t *)0x1FFF75E0UL == 512U &&
        (FLASH->OPTR & FLASH_OPTR_DBANK) && !(SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE);
}
void calibration_board_uid(uint32_t uid[3])
{
    for (unsigned i=0; i<3; ++i) { uid[i] = ((volatile const uint32_t *)0x1FFF7590UL)[i]; }
}
static bool wait_flash(void)
{
    uint32_t started = TIM2->CNT;
    while (FLASH->SR & FLASH_SR_BSY) {
        if ((uint32_t)(TIM2->CNT - started) > 15000000UL) { return false; }
    }
    return !(FLASH->SR & CAL_FLASH_ERRORS);
}
/* PWM on is refused except for the swing-arm pages: the arm holds with the
 * bridge running, and bank-1 code keeps running during bank-2 writes. */
static bool unlock_for(unsigned page)
{
    bool pwm_allowed = page == FLASH_ARM_PAGE || page == FLASH_ARM_PAGE + 1U;
    if (!calibration_flash_supported() || (!pwm_allowed && (TIM1->BDTR & TIM_BDTR_MOE)) ||
        (FLASH->SR & FLASH_SR_BSY)) { return false; }
    if (FLASH->CR & FLASH_CR_LOCK) { FLASH->KEYR = 0x45670123UL; FLASH->KEYR = 0xCDEF89ABUL; }
    FLASH->SR = CAL_FLASH_ERRORS | FLASH_SR_EOP;
    return !(FLASH->CR & FLASH_CR_LOCK);
}
static bool read_record(uint32_t base, unsigned slot, void *r, unsigned size)
{
    if (slot > 1U || !calibration_flash_supported() || (FLASH->SR & FLASH_SR_BSY)) { return false; }
    invalidate_data_cache();
    calibration_ecc_failed = false;
    reading_calibration = true;
    __DMB();
    volatile const uint32_t *source = (volatile const uint32_t *)(base + slot * CAL_PAGE_BYTES);
    for (unsigned i=0; i<size/4U; ++i) {
        uint32_t word = source[i];
        if (calibration_ecc_failed) { break; }
        memcpy((uint8_t *)r + 4U*i, &word, 4U);
    }
    __DSB();
    reading_calibration = false;
    return !calibration_ecc_failed;
}
static bool erase_record(unsigned first_page, unsigned slot)
{
    unsigned page = first_page + slot;
    /* Only this firmware's eight bank-2 pages may ever be erased. */
    if (slot > 1U || page < FLASH_STORAGE_FIRST_PAGE || page > FLASH_STORAGE_LAST_PAGE ||
        !unlock_for(page)) { return false; }
    uint32_t acr = suspend_write_cache();
    FLASH->CR = (FLASH->CR & ~(FLASH_CR_PNB_Msk | FLASH_CR_PG)) |
        FLASH_CR_PER | FLASH_CR_BKER | (page << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT;
    bool ok = wait_flash();
    if (FLASH->SR & FLASH_SR_BSY) { return false; }
    FLASH->CR &= ~(FLASH_CR_PER | FLASH_CR_BKER | FLASH_CR_PNB_Msk);
    FLASH->CR |= FLASH_CR_LOCK;
    resume_write_cache(acr, true);
    return ok;
}
static bool program_record(uint32_t base, unsigned size, unsigned slot, unsigned offset, const uint32_t *words)
{
    uint32_t target = base + slot * CAL_PAGE_BYTES + offset;
    if (slot > 1U || offset > size-8U || (offset & 7U) ||
        target < FLASH_ARM_BASE || target + 8U > FLASH_RESERVED_BASE ||
        !unlock_for((unsigned)((target - FLASH_BANK2_BASE) / CAL_PAGE_BYTES))) { return false; }
    uint32_t acr = suspend_write_cache();
    volatile uint32_t *address = (volatile uint32_t *)target;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    FLASH->CR |= FLASH_CR_PG;
    address[0] = words[0]; __ISB(); address[1] = words[1];
    if (!primask) { __enable_irq(); }
    bool ok = wait_flash();
    if (FLASH->SR & FLASH_SR_BSY) { return false; }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->CR |= FLASH_CR_LOCK;
    resume_write_cache(acr, false);
    return ok;
}
static bool read_slot(void *context, unsigned slot, calibration_record_t *r)
{ (void)context; return read_record(CAL_FLASH_BASE,slot,r,sizeof(*r)); }
static bool erase_slot(void *context, unsigned slot)
{ (void)context; return erase_record(FLASH_CALIBRATION_PAGE,slot); }
static bool program_slot(void *context, unsigned slot, unsigned offset, const uint32_t *words)
{ (void)context; return program_record(CAL_FLASH_BASE,sizeof(calibration_record_t),slot,offset,words); }
static bool read_parameters(void *context, unsigned slot, parameter_record_t *r)
{ (void)context; return read_record(PARAM_FLASH_BASE,slot,r,sizeof(*r)); }
static bool erase_parameters(void *context, unsigned slot)
{ (void)context; return erase_record(FLASH_PARAMETER_PAGE,slot); }
static bool program_parameters(void *context, unsigned slot, unsigned offset, const uint32_t *words)
{ (void)context; return program_record(PARAM_FLASH_BASE,sizeof(parameter_record_t),slot,offset,words); }
const parameter_io_t *parameter_flash_io(void)
{
    static const parameter_io_t io={0,read_parameters,erase_parameters,program_parameters};
    return &io;
}
const calibration_io_t *calibration_flash_io(void)
{
    static const calibration_io_t io = {0, read_slot, erase_slot, program_slot};
    return &io;
}
bool position_flash_idle(void)
{
    return !reading_calibration && !(FLASH->SR & FLASH_SR_BSY) &&
        (FLASH->CR & FLASH_CR_LOCK);
}
static bool read_position(void *context, unsigned page, unsigned index, position_record_t *r)
{
    (void)context;
    if (index>=POSITION_RECORDS_PER_PAGE) { return false; }
    return read_record(POSITION_FLASH_BASE+index*sizeof(*r),page,r,sizeof(*r));
}
static bool erase_position(void *context, unsigned page)
{ (void)context; return erase_record(FLASH_POSITION_PAGE,page); }
static bool program_position(void *context, unsigned page, unsigned offset, const uint32_t *words)
{ (void)context; return program_record(POSITION_FLASH_BASE,CAL_PAGE_BYTES,page,offset,words); }
static bool read_arm(void *context, unsigned slot, arm_record_t *r)
{ (void)context; return read_record(FLASH_ARM_BASE,slot,r,sizeof(*r)); }
static bool erase_arm(void *context, unsigned slot)
{ (void)context; return erase_record(FLASH_ARM_PAGE,slot); }
static bool program_arm(void *context, unsigned slot, unsigned offset, const uint32_t *words)
{ (void)context; return program_record(FLASH_ARM_BASE,sizeof(arm_record_t),slot,offset,words); }
const arm_io_t *arm_flash_io(void)
{
    static const arm_io_t io={0,read_arm,erase_arm,program_arm};
    return &io;
}
const position_io_t *position_flash_io(void)
{
    static const position_io_t io={0,read_position,erase_position,program_position};
    return &io;
}

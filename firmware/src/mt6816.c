#include "mt6816.h"

#include "stm32g473xx.h"

#define MT6816_REG_ANGLE_HIGH       0x03U
#define MT6816_REG_ANGLE_LOW        0x04U
#define MT6816_READ_COMMAND         0x80U

#define MT6816_CSN_PIN              (1UL << 12)
#define MT6816_SPI_AF               5UL
#define MT6816_SPI_POLL_LIMIT      512U
#define MT6816_READ_ATTEMPTS         2U
#define MT6816_SPI_ERROR_MASK       (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE | \
                                      SPI_SR_CRCERR)

/* PCLK1 is 150 MHz. BR=100 divides it by 32 for a 4.6875 MHz SPI clock. */
#define MT6816_SPI_CR1_CONFIG       (SPI_CR1_CPOL | SPI_CR1_CPHA | \
                                      SPI_CR1_MSTR | \
                                      SPI_CR1_SSM | SPI_CR1_SSI | \
                                      SPI_CR1_BR_2)
#define MT6816_SPI_CR2_CONFIG       SPI_CR2_DS_Msk

static bool mt6816_wait_sr_set(uint32_t mask)
{
    for (uint32_t count = 0U; count < MT6816_SPI_POLL_LIMIT; ++count) {
        if ((SPI2->SR & mask) == mask) {
            return true;
        }
    }
    return false;
}

static bool mt6816_wait_sr_clear(uint32_t mask)
{
    for (uint32_t count = 0U; count < MT6816_SPI_POLL_LIMIT; ++count) {
        if ((SPI2->SR & mask) == 0U) {
            return true;
        }
    }
    return false;
}

static void mt6816_csn_setup_delay(void)
{
    /* Twenty NOPs exceed both 100 ns setup and 0.5*SCK hold at 150 MHz.
     * A volatile loop took far longer and increased high-byte rollover and
     * ISR preemption between the three angle-register reads. */
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
}

static void mt6816_csn_hold_delay(void)
{
    mt6816_csn_setup_delay();
}

static void mt6816_spi_recover(void)
{
    GPIOB->BSRR = MT6816_CSN_PIN;
    SPI2->CR1 &= ~SPI_CR1_SPE;

    /* Peripheral reset clears every SPI error flag in a fixed number of
     * register accesses, including flags with different clear sequences. */
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_SPI2RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_SPI2RST;
    SPI2->CR2 = MT6816_SPI_CR2_CONFIG;
    SPI2->CR1 = MT6816_SPI_CR1_CONFIG | SPI_CR1_SPE;
}

static bool mt6816_read_register(uint8_t address, uint8_t *value,
                                 uint32_t *sample_cycle)
{
    uint16_t frame;
    uint16_t received;

    if (value == 0) {
        return false;
    }

    if (!mt6816_wait_sr_clear(SPI_SR_BSY) ||
        ((SPI2->SR & (MT6816_SPI_ERROR_MASK | SPI_SR_RXNE)) != 0U) ||
        !mt6816_wait_sr_set(SPI_SR_TXE)) {
        mt6816_spi_recover();
        return false;
    }

    frame = (uint16_t)((uint16_t)(MT6816_READ_COMMAND | (address & 0x7FU)) << 8);
    /* Keep CS assertion, setup and launch together. Otherwise an ADC IRQ
     * can insert tens of microseconds between CS falling and the timestamp.
     * Only this fixed setup is masked; all SPI wire waits stay preemptible. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    GPIOB->BSRR = MT6816_CSN_PIN << 16;
    __DSB();
    mt6816_csn_setup_delay();

    /* Timestamp the frame launch; the register byte follows eight command
     * clocks. SPI clocks run independently of a preempting ADC ISR. Mask
     * The fixed CS-to-launch interval also bounds uncertainty about the
     * sensor's internal register-latch edge. */
    uint32_t launch_cycle = TIM2->CNT;
    *(volatile uint16_t *)&SPI2->DR = frame;
    if (primask == 0U) { __enable_irq(); }
    if (sample_cycle != 0) {
        *sample_cycle = launch_cycle + 8U * 32U;
    }

    if (!mt6816_wait_sr_set(SPI_SR_RXNE)) {
        mt6816_spi_recover();
        return false;
    }
    received = *(volatile uint16_t *)&SPI2->DR;

    if (!mt6816_wait_sr_clear(SPI_SR_BSY) ||
        ((SPI2->SR & MT6816_SPI_ERROR_MASK) != 0U)) {
        mt6816_spi_recover();
        return false;
    }

    mt6816_csn_hold_delay();
    GPIOB->BSRR = MT6816_CSN_PIN;
    *value = (uint8_t)received;
    return true;
}

static bool mt6816_even_parity_ok(uint16_t value)
{
    value ^= (uint16_t)(value >> 8);
    value ^= (uint16_t)(value >> 4);
    value ^= (uint16_t)(value >> 2);
    value ^= (uint16_t)(value >> 1);
    return (value & 1U) == 0U;
}

void mt6816_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN;
    (void)RCC->AHB2ENR;
    (void)RCC->APB1ENR1;

    RCC->APB1RSTR1 |= RCC_APB1RSTR1_SPI2RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_SPI2RST;

    /* PB12 is software CSN. PB13/PB14/PB15 are SPI2 SCK/MISO/MOSI AF5. */
    GPIOB->BSRR = MT6816_CSN_PIN;
    GPIOB->OTYPER &= ~((1UL << 12) | (1UL << 13) |
                       (1UL << 14) | (1UL << 15));
    GPIOB->PUPDR &= ~((3UL << 24) | (3UL << 26) |
                      (3UL << 28) | (3UL << 30));
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~((3UL << 24) | (3UL << 26) |
                                         (3UL << 28) | (3UL << 30))) |
                       (2UL << 24) | (2UL << 26) |
                       (2UL << 28) | (2UL << 30);
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~((0xFUL << 20) | (0xFUL << 24) |
                                        (0xFUL << 28))) |
                     (MT6816_SPI_AF << 20) | (MT6816_SPI_AF << 24) |
                     (MT6816_SPI_AF << 28);
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << 24) | (3UL << 26) |
                                     (3UL << 28) | (3UL << 30))) |
                   (1UL << 24) | (2UL << 26) |
                   (2UL << 28) | (2UL << 30);

    SPI2->CR1 = MT6816_SPI_CR1_CONFIG;
    SPI2->CR2 = MT6816_SPI_CR2_CONFIG;
    SPI2->CR1 |= SPI_CR1_SPE;
}

static bool mt6816_read_once(mt6816_sample_t *sample)
{
    uint8_t angle_high_before;
    uint8_t angle_high_after;
    uint8_t angle_low;
    uint16_t parity_word;

    if (sample == 0) {
        return false;
    }

    sample->raw_angle = 0U;
    sample->io_ok = false;
    sample->parity_ok = false;
    sample->no_magnet = false;
    sample->sample_cycle = 0U;
    sample->first_frame_cycle = 0U;
    sample->low_frame_cycle = 0U;

    /* The repeated high register detects an update between the two angle
     * bytes without an unbounded retry. Three 16-clock frames at 4.6875 MHz
     * contribute 10.24 us of normal wire time; every wait is capped. */
    if (!mt6816_read_register(MT6816_REG_ANGLE_HIGH, &angle_high_before,
                              &sample->first_frame_cycle) ||
        !mt6816_read_register(MT6816_REG_ANGLE_LOW, &angle_low,
                              &sample->low_frame_cycle) ||
        !mt6816_read_register(MT6816_REG_ANGLE_HIGH, &angle_high_after, 0)) {
        return false;
    }

    parity_word = (uint16_t)(((uint16_t)angle_high_before << 8) | angle_low);
    sample->raw_angle = (uint16_t)(((uint16_t)angle_high_before << 6) |
                                   ((uint16_t)angle_low >> 2));
    sample->io_ok = angle_high_before == angle_high_after;
    sample->parity_ok = mt6816_even_parity_ok(parity_word);
    sample->no_magnet = (angle_low & (1U << 1)) != 0U;

    bool valid = sample->io_ok && sample->parity_ok && !sample->no_magnet;
    if (valid) {
        /* The bench capture shows that delaying 0x04 by one ADC ISR does
         * not delay the returned angle by the same amount. Anchor the pair
         * to its initial 0x03 read; a late 0x04 timestamp otherwise creates
         * a roughly 9-degree electrical jump at 2500 rpm / 21 pole pairs.
         * Keep both frame times so this can be checked in live traces. */
        sample->sample_cycle = sample->first_frame_cycle;
    }
    return valid;
}

bool mt6816_read(mt6816_sample_t *sample)
{
    if (sample == 0) {
        return false;
    }

    /* Angle registers update continuously and are read in separate SPI
     * frames. One bounded retry rejects a torn high/low register snapshot. */
    for (uint32_t attempt = 0U; attempt < MT6816_READ_ATTEMPTS; ++attempt) {
        if (mt6816_read_once(sample)) {
            return true;
        }
    }
    return false;
}

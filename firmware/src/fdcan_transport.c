/* CP2624 V02: PA11 RX, PA12 TX (AF9), PA3 -> R54 -> TJA1044GT/3Z STB (low=normal).
 * Classical CAN 2.0A only (FDOE/BRSE off): 500 kbit/s from PLLQ = 50 MHz,
 * 20 tq per bit, sample point 80%. STM32G4 has FIXED 212-word message RAM
 * slices, unlike the STM32H7 M_CAN layout. */
#include "fdcan_transport.h"
#include "fdcan_events.h"
#include "stm32g473xx.h"
#include "board_pins.h"
#include <string.h>

#define RX_QUEUE 64U
#define RAM_WORDS 212U
#define RX0_WORD 44U
#define TX_WORD 158U
#define ELEMENT_WORDS 18U
#define TX_TIMEOUT_MS 20U
_Static_assert(FDCAN_EV_RF0L == FDCAN_IR_RF0L && FDCAN_EV_MRAF == FDCAN_IR_MRAF &&
               FDCAN_EV_BO == FDCAN_IR_BO && FDCAN_EV_WDI == FDCAN_IR_WDI, "FDCAN IR bits");
/* Standard filter element: SFT = 1 dual ID, SFEC = 1 store in RX FIFO 0. */
#define DUAL_ID(a, b) ((1UL << 30) | (1UL << 27) | ((uint32_t)(a) << 16) | (uint32_t)(b))

static joint_can_frame_t queue[RX_QUEUE];
static volatile unsigned head, tail;
static volatile uint32_t errors;
static volatile fdcan_counters_t counters; /* since boot, kept across a CAN re-init */
static uint32_t tx_time[3], now_ms, recovery_ms, bus_off_since;
static bool restarted, bus_off_seen;
static bool initialized;
static volatile uint32_t *const ram = (volatile uint32_t *)SRAMCAN_BASE;

static bool wait_init(bool set)
{
    for (unsigned i = 0; i < 1000000U; ++i) {
        if (((FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0) == set) { return true; }
    }
    return false;
}

bool fdcan_transport_init(uint8_t node)
{
    if (!node || node > 127U) { return false; }
    initialized = false;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC->AHB2ENR;
    BOARD_CAN_STB_GPIO->BSRR = 1UL << BOARD_CAN_STB_PIN;
    BOARD_CAN_STB_GPIO->MODER = (BOARD_CAN_STB_GPIO->MODER & ~(3UL << (BOARD_CAN_STB_PIN * 2U))) |
        (1UL << (BOARD_CAN_STB_PIN * 2U));
    BOARD_CAN_STB_GPIO->OTYPER &= ~(1UL << BOARD_CAN_STB_PIN);
    BOARD_CAN_STB_GPIO->PUPDR &= ~(3UL << (BOARD_CAN_STB_PIN * 2U));
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL_Msk) | RCC_CCIPR_FDCANSEL_0;
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    if (!wait_init(true)) { return false; }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN_CONFIG->CKDIV = 0; /* undivided PLLQ */
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE; /* FDOE = BRSE = 0: Classical CAN */
    /* 50 MHz / 5 = 10 MHz tq; 1 + 15 + 4 tq = 500 kbit/s, SJW 4 tq. */
    FDCAN1->NBTP = (4UL << FDCAN_NBTP_NBRP_Pos) | (14UL << FDCAN_NBTP_NTSEG1_Pos) |
        (3UL << FDCAN_NBTP_NTSEG2_Pos) | (3UL << FDCAN_NBTP_NSJW_Pos);
    for (unsigned i = 0; i < RAM_WORDS; ++i) { ram[i] = 0; }
    /* Accept NMT 0x000, SYNC 0x080, RPDO1/2 and SDO requests; nothing else. */
    ram[0] = DUAL_ID(0x000U, 0x080U);
    ram[1] = DUAL_ID(0x200U + node, 0x300U + node);
    ram[2] = DUAL_ID(0x600U + node, 0x600U + node);
    /* Three standard filters, no extended filters; reject non-matching and
     * remote frames of both formats. */
    FDCAN1->RXGFC = (3UL << FDCAN_RXGFC_LSS_Pos) | (0UL << FDCAN_RXGFC_LSE_Pos) |
        (2UL << FDCAN_RXGFC_ANFS_Pos) | (2UL << FDCAN_RXGFC_ANFE_Pos) |
        FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
    FDCAN1->TXBC = 0; /* FIFO mode, hardware fixes three elements */
    FDCAN1->IR = 0xFFFFFFFFUL;
    FDCAN1->IE = FDCAN_IE_RF0NE | FDCAN_IE_RF0LE | FDCAN_IE_BOE | FDCAN_IE_MRAFE | FDCAN_IE_WDIE;
    FDCAN1->ILS = 0;
    FDCAN1->ILE = FDCAN_ILE_EINT0;
    head = tail = 0;
    errors = 0;
    recovery_ms = 0;
    restarted = bus_off_seen = false;
    memset(tx_time, 0, sizeof(tx_time));
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 22) | (3UL << 24))) | (2UL << 22) | (2UL << 24);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((15UL << 12) | (15UL << 16))) | (9UL << 12) | (9UL << 16);
    GPIOA->OSPEEDR |= (3UL << 22) | (3UL << 24);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~((3UL << 22) | (3UL << 24))) | (1UL << 22);
    __DSB();
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    if (!wait_init(false)) { return false; }
    NVIC_SetPriority(FDCAN1_IT0_IRQn, 3U);
    NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    BOARD_CAN_STB_GPIO->BSRR = 1UL << (BOARD_CAN_STB_PIN + 16U);
    initialized = true;
    return true;
}

void FDCAN1_IT0_IRQHandler(void)
{
    uint32_t pending = FDCAN1->IR;
    FDCAN1->IR = pending;
    fdcan_counters_t local = {counters.bus_off, counters.rx_lost};
    errors |= fdcan_events_account(pending, (FDCAN1->PSR & FDCAN_PSR_BO) != 0U, &local);
    counters.bus_off = local.bus_off;
    counters.rx_lost = local.rx_lost;
    /* Bound ISR work; ADC and encoder retain higher priority. */
    for (unsigned budget = 0; budget < 3U && (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL_Msk); ++budget) {
        unsigned index = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI_Msk) >> FDCAN_RXF0S_F0GI_Pos;
        if (index >= 3U) { errors |= FDCAN_IR_MRAF; break; }
        volatile uint32_t *p = ram + RX0_WORD + index * ELEMENT_WORDS;
        uint32_t a = p[0], b = p[1];
        unsigned next = (head + 1U) % RX_QUEUE;
        if (next == tail) {
            ++counters.rx_lost;
        } else {
            joint_can_frame_t *f = &queue[head];
            unsigned dlc = (b >> 16) & 15U;
            f->extended = (a & (1UL << 30)) != 0;
            f->remote = (a & (1UL << 29)) != 0;
            f->id = f->extended ? (a & 0x1FFFFFFFUL) : ((a >> 18) & 0x7FFU);
            f->length = (uint8_t)(dlc > 8U ? 8U : dlc); /* Classical CAN: DLC 9..15 = 8 bytes */
            uint32_t w0 = p[2], w1 = p[3];
            for (unsigned i = 0; i < 4U; ++i) {
                f->data[i] = (uint8_t)(w0 >> (8U * i));
                f->data[4U + i] = (uint8_t)(w1 >> (8U * i));
            }
            __DMB();
            head = next;
        }
        FDCAN1->RXF0A = index;
    }
}

bool fdcan_transport_receive(joint_can_frame_t *f)
{
    unsigned current = tail;
    if (current == head) { return false; }
    *f = queue[current];
    __DMB();
    tail = (current + 1U) % RX_QUEUE;
    return true;
}

bool fdcan_transport_send(const joint_can_frame_t *f)
{
    if (!initialized || (FDCAN1->CCCR & FDCAN_CCCR_INIT) || f->extended || f->remote ||
        f->length > 8U || f->id > 0x7FFUL || (FDCAN1->TXFQS & FDCAN_TXFQS_TFQF)) { return false; }
    unsigned index = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI_Msk) >> FDCAN_TXFQS_TFQPI_Pos;
    if (index >= 3U) { return false; }
    volatile uint32_t *p = ram + TX_WORD + index * ELEMENT_WORDS;
    uint32_t w0 = 0, w1 = 0;
    for (unsigned i = 0; i < 4U; ++i) {
        if (i < f->length) { w0 |= (uint32_t)f->data[i] << (8U * i); }
        if (4U + i < f->length) { w1 |= (uint32_t)f->data[4U + i] << (8U * i); }
    }
    p[0] = f->id << 18;              /* standard ID, data frame, ESI 0 */
    p[1] = (uint32_t)f->length << 16; /* FDF = BRS = 0 */
    p[2] = w0;
    p[3] = w1;
    tx_time[index] = now_ms;
    __DMB();
    FDCAN1->TXBAR = 1UL << index;
    return true;
}

void fdcan_transport_service(uint32_t now)
{
    now_ms = now;
    if (!initialized) { return; }
    /* A board powered before the adapter may enter bus-off. Recover only
     * the transport; the protocol's fault handling stays in can_service().
     * Never replay pending control transmissions. */
    if (!(FDCAN1->PSR & FDCAN_PSR_BO) || !(FDCAN1->CCCR & FDCAN_CCCR_INIT)) {
        bus_off_seen = false;
    } else {
        if (!bus_off_seen) { bus_off_seen = true; bus_off_since = now; }
        if ((uint32_t)(now - bus_off_since) >= fdcan_bus_off_delay_ms(restarted, bus_off_since - recovery_ms)) {
            FDCAN1->TXBCR = 7U;
            recovery_ms = now;
            restarted = true;
            bus_off_seen = false;
            FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
        }
    }
    /* A frame nobody acknowledges for 20 ms is dropped; SDO clients retry. */
    uint32_t pending = FDCAN1->TXBRP;
    for (unsigned i = 0; i < 3U; ++i) {
        if ((pending & (1UL << i)) && now - tx_time[i] >= TX_TIMEOUT_MS) { FDCAN1->TXBCR = 1UL << i; }
    }
}

bool fdcan_transport_tx_idle(void)
{
    return !initialized || (FDCAN1->TXBRP & 7U) == 0U;
}

uint32_t fdcan_transport_take_errors(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t value = errors;
    errors = 0;
    if (!mask) { __enable_irq(); }
    return value;
}

uint32_t fdcan_transport_status(void)
{
    return initialized ? FDCAN1->PSR : 0xFFFFFFFFUL;
}

void fdcan_transport_counters(uint32_t *tec, uint32_t *rec, uint32_t *bus_off, uint32_t *rx_lost)
{
    uint32_t ecr = initialized ? FDCAN1->ECR : 0U;
    *tec = (ecr & FDCAN_ECR_TEC_Msk) >> FDCAN_ECR_TEC_Pos;
    *rec = (ecr & FDCAN_ECR_REC_Msk) >> FDCAN_ECR_REC_Pos;
    *bus_off = counters.bus_off;
    *rx_lost = counters.rx_lost;
}

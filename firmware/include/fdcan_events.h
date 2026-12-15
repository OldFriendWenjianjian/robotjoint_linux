#ifndef FDCAN_EVENTS_H
#define FDCAN_EVENTS_H
/* FDCAN interrupt flags (IR register bit positions, RM0440). Pure C so the PC
 * tests can run the classification that fdcan_transport.c uses. */
#include <stdbool.h>
#include <stdint.h>
#define FDCAN_EV_RF0L (1UL << 2)  /* RX FIFO 0 message lost */
#define FDCAN_EV_MRAF (1UL << 14) /* message RAM access failure */
#define FDCAN_EV_BO   (1UL << 19) /* bus-off */
#define FDCAN_EV_WDI  (1UL << 20) /* message RAM watchdog */
#define FDCAN_EV_FATAL (FDCAN_EV_MRAF | FDCAN_EV_WDI)

typedef struct { uint32_t bus_off, rx_lost; } fdcan_counters_t;

/* IR.BO means "bus-off status changed": it fires on entry and on exit. Only
 * the entry (PSR.BO still set) counts as a bus-off. */
/* Bus-off and a lost RX frame are only counted: the host's control frames are
 * watched by the 0x2003 timer and the 1500 ms host heartbeat, which stop the
 * motor if they really stop. Returns the events that stay fatal. */
static inline uint32_t fdcan_events_account(uint32_t events, bool bus_off_now, fdcan_counters_t *counters)
{
    if (events & FDCAN_EV_RF0L) { ++counters->rx_lost; }
    if ((events & FDCAN_EV_BO) && bus_off_now) { ++counters->bus_off; }
    return events & FDCAN_EV_FATAL;
}

/* Wait before leaving bus-off. A one-off bus-off restarts after 20 ms (the
 * hardware adds 128 x 11 recessive bits). A bus-off less than 1 s after the
 * previous restart means the fault persists (short, wrong clock): wait 250 ms
 * so the node does not fire error frames every ~23 ms. */
static inline uint32_t fdcan_bus_off_delay_ms(bool restarted_before, uint32_t ms_since_last_restart)
{
    return restarted_before && ms_since_last_restart < 1000U ? 250U : 20U;
}
#endif

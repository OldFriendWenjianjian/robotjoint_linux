#include "test.h"
#include "fdcan_events.h"

/* F2: bus-off and a lost RX frame are counted, never fatal; message RAM
 * faults stay fatal. IR.BO also fires when bus-off ends: only the entry counts. */
void test_fdcan(void)
{
    fdcan_counters_t c = {0, 0};
    CHECK_EQ(fdcan_events_account(0, false, &c), 0);
    CHECK_EQ(fdcan_events_account(FDCAN_EV_BO, true, &c), 0);
    CHECK_EQ(c.bus_off, 1);
    CHECK_EQ(c.rx_lost, 0);
    /* The same event when the node has left bus-off again: not a new bus-off. */
    CHECK_EQ(fdcan_events_account(FDCAN_EV_BO, false, &c), 0);
    CHECK_EQ(c.bus_off, 1);
    CHECK_EQ(fdcan_events_account(FDCAN_EV_RF0L, false, &c), 0);
    CHECK_EQ(c.bus_off, 1);
    CHECK_EQ(c.rx_lost, 1);
    CHECK_EQ(fdcan_events_account(FDCAN_EV_BO | FDCAN_EV_RF0L, true, &c), 0);
    CHECK_EQ(c.bus_off, 2);
    CHECK_EQ(c.rx_lost, 2);
    CHECK_EQ(fdcan_events_account(FDCAN_EV_MRAF, false, &c), FDCAN_EV_MRAF);
    CHECK_EQ(fdcan_events_account(FDCAN_EV_WDI | FDCAN_EV_BO, true, &c), FDCAN_EV_WDI);
    CHECK_EQ(c.bus_off, 3);
    /* Unrelated flags (RX new message, TX complete, warning) are ignored. */
    CHECK_EQ(fdcan_events_account(0xFFFFFFFFUL & ~(FDCAN_EV_RF0L | FDCAN_EV_BO | FDCAN_EV_MRAF | FDCAN_EV_WDI), true, &c), 0);
    CHECK_EQ(c.bus_off, 3);
    CHECK_EQ(c.rx_lost, 2);

    /* Restart delay: 20 ms for a one-off, 250 ms for a repeat within 1 s. */
    CHECK_EQ(fdcan_bus_off_delay_ms(false, 0), 20);
    CHECK_EQ(fdcan_bus_off_delay_ms(false, 5), 20);
    CHECK_EQ(fdcan_bus_off_delay_ms(true, 23), 250);
    CHECK_EQ(fdcan_bus_off_delay_ms(true, 999), 250);
    CHECK_EQ(fdcan_bus_off_delay_ms(true, 1000), 20);
    CHECK_EQ(fdcan_bus_off_delay_ms(true, 60000), 20);
}

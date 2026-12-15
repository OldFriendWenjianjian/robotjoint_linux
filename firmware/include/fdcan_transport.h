#ifndef FDCAN_TRANSPORT_H
#define FDCAN_TRANSPORT_H
/* FDCAN1 as a Classical CAN 2.0A node, 500 kbit/s. The acceptance filter
 * passes only 0x000, 0x080, 0x200+N, 0x300+N and 0x600+N standard frames. */
#include "joint_can.h"
bool fdcan_transport_init(uint8_t node);
bool fdcan_transport_send(const joint_can_frame_t *frame);
bool fdcan_transport_receive(joint_can_frame_t *frame);
void fdcan_transport_service(uint32_t now);
/* No frame waits in the TX FIFO. */
bool fdcan_transport_tx_idle(void);
/* Only the events that must stop the joint (message RAM faults). Bus-off and
 * lost RX frames are counted, see fdcan_transport_counters(). */
uint32_t fdcan_transport_take_errors(void);
/* Error counters (ECR) and event counts since boot. */
void fdcan_transport_counters(uint32_t *tec, uint32_t *rec, uint32_t *bus_off, uint32_t *rx_lost);
uint32_t fdcan_transport_status(void);
#endif

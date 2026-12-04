#ifndef JOINT_RS485_H
#define JOINT_RS485_H
#include <stdbool.h>
#include <stdint.h>
#define RS485_PAYLOAD_MAX 4096U
#define RS485_COMMAND_MAX 63U
#ifndef JOINT_RS485_NODE_ID
#define JOINT_RS485_NODE_ID 1U
#endif
#if JOINT_RS485_NODE_ID < 1 || JOINT_RS485_NODE_ID > 247
#error "RS485 node must be 1..247"
#endif
typedef struct {
    uint8_t rx[RS485_COMMAND_MAX+10U], tx[RS485_PAYLOAD_MAX+10U];
    uint16_t rx_size, payload_size, sequence;
    volatile uint16_t tx_size;
    uint32_t last_rx_ms;
    uint8_t node;
    bool ready, collecting, overflow;
} joint_rs485_t;
uint16_t joint_rs485_crc(const uint8_t *,uint16_t);
void joint_rs485_init(joint_rs485_t *,uint8_t);
void joint_rs485_receive(joint_rs485_t *,uint8_t,uint32_t);
bool joint_rs485_command(joint_rs485_t *,char *);
void joint_rs485_putc(joint_rs485_t *,uint8_t);
void joint_rs485_finish(joint_rs485_t *);
#endif

#include "joint_rs485.h"
#include <string.h>
uint16_t joint_rs485_crc(const uint8_t *data,uint16_t length)
{
    uint16_t crc=0xFFFFU;
    for (uint16_t i=0;i<length;++i) {
        crc^=data[i];
        for (unsigned b=0;b<8;++b) { crc=(crc&1U)?(uint16_t)((crc>>1)^0xA001U):(uint16_t)(crc>>1); }
    }
    return crc;
}
void joint_rs485_init(joint_rs485_t *s,uint8_t node)
{ memset(s,0,sizeof(*s)); s->node=node; }
void joint_rs485_receive(joint_rs485_t *s,uint8_t byte,uint32_t now)
{
    if (s->ready || s->collecting || s->tx_size) { return; }
    if (now-s->last_rx_ms>100U) { s->rx_size=0; }
    s->last_rx_ms=now;
    if (!s->rx_size && byte!=0xA5) { return; }
    if (s->rx_size==1 && byte!=0x5A) { s->rx_size=byte==0xA5?1U:0U; return; }
    s->rx[s->rx_size++]=byte;
    if (s->rx_size<8) { return; }
    uint16_t length=(uint16_t)(s->rx[6]|((uint16_t)s->rx[7]<<8));
    if (!length || length>RS485_COMMAND_MAX) { s->rx_size=0; return; }
    if (s->rx_size<length+10U) { return; }
    uint16_t crc=joint_rs485_crc(s->rx+2,(uint16_t)(length+6U));
    if (s->rx[2]==s->node && s->rx[3]==1 && s->rx[length+8U]==(uint8_t)crc &&
        s->rx[length+9U]==(uint8_t)(crc>>8)) {
        bool text=true;
        for (uint16_t i=0;i<length;++i) { if (s->rx[8U+i]<32 || s->rx[8U+i]>126) { text=false; } }
        s->ready=text;
    }
    if (!s->ready) { s->rx_size=0; }
}
bool joint_rs485_command(joint_rs485_t *s,char *command)
{
    if (!s->ready) { return false; }
    uint16_t length=(uint16_t)(s->rx[6]|((uint16_t)s->rx[7]<<8));
    memcpy(command,s->rx+8,length); command[length]='\0';
    s->sequence=(uint16_t)(s->rx[4]|((uint16_t)s->rx[5]<<8));
    s->ready=false; s->rx_size=0; s->payload_size=0; s->overflow=false; s->collecting=true;
    return true;
}
void joint_rs485_putc(joint_rs485_t *s,uint8_t byte)
{
    if (!s->collecting) { return; }
    if (s->payload_size>=RS485_PAYLOAD_MAX) { s->overflow=true; return; }
    s->tx[8U+s->payload_size++]=byte;
}
void joint_rs485_finish(joint_rs485_t *s)
{
    if (!s->collecting) { return; }
    if (s->overflow) {
        static const char error[]="ERR RESPONSE OVERFLOW\r\n";
        s->payload_size=sizeof(error)-1U; memcpy(s->tx+8,error,s->payload_size);
    }
    uint8_t *p=s->tx;
    p[0]=0xA5; p[1]=0x5A; p[2]=s->node; p[3]=2;
    p[4]=(uint8_t)s->sequence; p[5]=(uint8_t)(s->sequence>>8);
    p[6]=(uint8_t)s->payload_size; p[7]=(uint8_t)(s->payload_size>>8);
    uint16_t crc=joint_rs485_crc(p+2,(uint16_t)(s->payload_size+6U));
    p[8U+s->payload_size]=(uint8_t)crc; p[9U+s->payload_size]=(uint8_t)(crc>>8);
    s->tx_size=(uint16_t)(s->payload_size+10U); s->collecting=false;
}

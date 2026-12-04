#ifndef STORAGE_CRC_H
#define STORAGE_CRC_H
#include <stdint.h>
/* CRC-32 (IEEE 802.3, reflected 0xEDB88320, init/xorout 0xFFFFFFFF).
 * storage_crc32("123456789") == 0xCBF43926. */
static inline uint32_t storage_crc32(const void *data, unsigned size)
{
    const uint8_t *p=(const uint8_t *)data;
    uint32_t crc=0xFFFFFFFFUL;
    while (size--) {
        crc^=*p++;
        for (unsigned i=0;i<8U;++i) { crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0U); }
    }
    return ~crc;
}
#endif

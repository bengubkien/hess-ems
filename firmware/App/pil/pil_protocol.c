/**
 * @file   pil_protocol.c
 * @brief  Bitwise CRC-16/CCITT-FALSE and in-place PIL frame sealing.
 */
#include "pil_protocol.h"

/* ---- Private constants --------------------------------------------------- */

/* CRC-16/CCITT-FALSE generator polynomial: x^16 + x^12 + x^5 + 1. */
#define PIL_CRC_POLY 0x1021u

/* ---- Public functions ---------------------------------------------------- */

uint16_t pil_crc16(uint16_t crc, const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);

        /* MSB-first polynomial division; shift in uint32_t to avoid signed shift UB. */
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)(((uint32_t)crc << 1u) ^ PIL_CRC_POLY);
            } else {
                crc = (uint16_t)((uint32_t)crc << 1u);
            }
        }
    }

    return crc;
}

size_t pil_frame_seal(uint8_t *frame, uint8_t sync, uint8_t cmd, uint16_t len)
{
    frame[0] = sync;
    frame[1] = cmd;
    pil_put_u16_le(&frame[2], len);

    /* CRC covers [cmd, len, payload] starting at frame[1]. */
    const uint16_t crc = pil_crc16(PIL_CRC_INIT, &frame[1], 3u + (size_t)len);
    pil_put_u16_le(&frame[4u + (size_t)len], crc);

    return PIL_FRAME_OVERHEAD + (size_t)len;
}

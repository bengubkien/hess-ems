/**
 * @file   pil_protocol.h
 * @brief  Binary request/response wire format, little-endian helpers, and CRC-16.
 *
 * Frame layout: sync(1) | cmd(1) | len(2 LE) | payload(len) | crc(2 LE).
 * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) covers cmd, len, and payload.
 * Pure C11, endian-safe, alignment-safe, zero HAL dependencies.
 */
#ifndef PIL_PROTOCOL_H
#define PIL_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ---- Public constants -------------------------------------------------- */

#define PIL_SYNC_REQ        0xA5u
#define PIL_SYNC_RSP        0x5Au

#define PIL_RSP_BIT         0x80u
#define PIL_RSP_ERROR       0xFFu

#define PIL_MAX_PAYLOAD     1024u
#define PIL_FRAME_OVERHEAD  6u
#define PIL_MAX_FRAME       (PIL_MAX_PAYLOAD + PIL_FRAME_OVERHEAD)

#define PIL_STEP_WANT_H     0x01u
#define PIL_CRC_INIT        0xFFFFu

/* ---- Public types ---------------------------------------------------- */

typedef enum{
    PIL_CMD_INFO    = 0x01,
    PIL_CMD_OCV     = 0x10,
    PIL_CMD_LUT     = 0x11,
    PIL_CMD_NN      = 0x12,
    PIL_CMD_STEP    = 0x20,
} pil_cmd_t;

typedef enum{
    PIL_ERR_CRC             = 1,
    PIL_ERR_LENGTH          = 2,
    PIL_ERR_COMMAND         = 3,
    PIL_ERR_INCONSISTENT    = 4,
    PIL_ERR_ARGUMENT        = 5,
} pil_err_t;

/* ---- Public API ---------------------------------------------------------- */

/** @brief Serialize a uint16_t in little-endian byte order. */
static inline void pil_put_u16_le(uint8_t dst[2], uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

/** @brief Serialize a uint32_t in little-endian byte order. */
static inline void pil_put_u32_le(uint8_t dst[4], uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

/** @brief Serialize an IEEE-754 binary32 float in little-endian byte order. */
static inline void pil_put_f32_le(uint8_t dst[4], float v)
{
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(v));
    pil_put_u32_le(dst, u);
}

/** @brief Deserialize a little-endian uint16_t. */
static inline uint16_t pil_get_u16_le(const uint8_t src[2])
{
    return (uint16_t)((uint16_t)src[0] | (uint16_t)((uint16_t)src[1] << 8u));
}

/** @brief Deserialize a little-endian uint32_t. */
static inline uint32_t pil_get_u32_le(const uint8_t src[4])
{
    return (uint32_t)((uint32_t)src[0] | (uint32_t)((uint32_t)src[1] << 8u) |
                      (uint32_t)((uint32_t)src[2] << 16u) | (uint32_t)((uint32_t)src[3] << 24u));
}

/** @brief Deserialize a little-endian IEEE-754 binary32 float. */
static inline float pil_get_f32_le(const uint8_t src[4])
{
    const uint32_t u = pil_get_u32_le(src);
    float v          = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

/**
 * @brief  Update a streaming CRC-16/CCITT-FALSE checksum.
 *
 * Polynomial 0x1021, initial value PIL_CRC_INIT (0xFFFF), MSB-first, no
 * reflection, no final XOR. Check value for ASCII "123456789" is 0x29B1.
 *
 * @param  crc   Running CRC seed (pass PIL_CRC_INIT to start a new frame).
 * @param  data  Input byte buffer (may be NULL if n == 0).
 * @param  n     Number of bytes to process.
 * @return       Updated 16-bit CRC value.
 */
uint16_t pil_crc16(uint16_t crc, const uint8_t *data, size_t n);

/**
 * @brief  Seal a PIL frame in place with header and trailing CRC-16.
 *
 * The caller must already have written the @p len payload bytes starting at
 * frame[4]. Buffer @p frame must hold at least PIL_FRAME_OVERHEAD + @p len
 * bytes, and @p len must not exceed PIL_MAX_PAYLOAD.
 *
 * @param  frame  Frame buffer with payload at frame[4 .. 4 + len - 1].
 * @param  sync   Sync byte (PIL_SYNC_REQ or PIL_SYNC_RSP).
 * @param  cmd    Command or response/error opcode.
 * @param  len    Payload length in bytes (<= PIL_MAX_PAYLOAD).
 * @return        Total sealed frame size in bytes (PIL_FRAME_OVERHEAD + len).
 */
size_t pil_frame_seal(uint8_t *frame, uint8_t sync, uint8_t cmd, uint16_t len);

#endif /* PIL_PROTOCOL_H */

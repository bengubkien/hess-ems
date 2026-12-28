/**
 * @file   test_pil_protocol.c
 * @brief  Unity tests for PIL little-endian packing, CRC-16/CCITT-FALSE, and framing.
 */
#include "pil_protocol.h"
#include "unity.h"
#include "vec_io.h"
#include <math.h>
#include <stdint.h>

void setUp(void) {}
void tearDown(void) {}

static void test_le_pack_unpack_roundtrip(void)
{
    uint8_t b2[2];
    pil_put_u16_le(b2, 0x1234u);
    TEST_ASSERT_EQUAL_HEX8(0x34u, b2[0]);
    TEST_ASSERT_EQUAL_HEX8(0x12u, b2[1]);
    TEST_ASSERT_EQUAL_HEX16(0x1234u, pil_get_u16_le(b2));

    uint8_t b4[4];
    pil_put_u32_le(b4, 0xDEADBEEFu);
    TEST_ASSERT_EQUAL_HEX8(0xEFu, b4[0]);
    TEST_ASSERT_EQUAL_HEX8(0xBEu, b4[1]);
    TEST_ASSERT_EQUAL_HEX8(0xADu, b4[2]);
    TEST_ASSERT_EQUAL_HEX8(0xDEu, b4[3]);
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEFu, pil_get_u32_le(b4));

    /* Float round-trip across normal, negative, zero, and +/-Inf IEEE-754 bit patterns. */
    static const float vals[] = {0.0f, -0.0f, 1.0f, -372830.281f, 1.5e-6f, INFINITY, -INFINITY};
    const size_t n            = sizeof(vals) / sizeof(vals[0]);

    for (size_t i = 0; i < n; i++) {
        pil_put_f32_le(b4, vals[i]);
        const float got = pil_get_f32_le(b4);
        TEST_ASSERT_TRUE(vec_bit_equal(vals[i], got));
    }

    /* Check exact IEEE-754 wire bytes of 1.0f = 0x3F800000 little-endian. */
    pil_put_f32_le(b4, 1.0f);
    TEST_ASSERT_EQUAL_HEX8(0x00u, b4[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, b4[1]);
    TEST_ASSERT_EQUAL_HEX8(0x80u, b4[2]);
    TEST_ASSERT_EQUAL_HEX8(0x3Fu, b4[3]);
}

static void test_crc16_check_value_and_streaming(void)
{
    static const uint8_t check[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

    /* Empty input leaves seed unchanged. */
    TEST_ASSERT_EQUAL_HEX16(PIL_CRC_INIT, pil_crc16(PIL_CRC_INIT, NULL, 0u));

    /* Standard CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1. */
    TEST_ASSERT_EQUAL_HEX16(0x29B1u, pil_crc16(PIL_CRC_INIT, check, sizeof check));

    /* Streaming across two chunks gives the exact same checksum. */
    uint16_t stream = pil_crc16(PIL_CRC_INIT, &check[0], 4u);
    stream          = pil_crc16(stream, &check[4], 5u);
    TEST_ASSERT_EQUAL_HEX16(0x29B1u, stream);

    /* Flipping any single bit must change the CRC. */
    uint8_t flipped[9];
    memcpy(flipped, check, sizeof flipped);
    flipped[4] ^= 0x01u;
    TEST_ASSERT_TRUE(pil_crc16(PIL_CRC_INIT, flipped, sizeof flipped) != 0x29B1u);
}

static void test_frame_seal_empty_and_payload(void)
{
    uint8_t frame[PIL_MAX_FRAME];

    /* 0-byte payload (e.g. INFO request). */
    const size_t n0 = pil_frame_seal(frame, PIL_SYNC_REQ, PIL_CMD_INFO, 0u);
    TEST_ASSERT_EQUAL_UINT(PIL_FRAME_OVERHEAD, n0);
    TEST_ASSERT_EQUAL_HEX8(PIL_SYNC_REQ, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(PIL_CMD_INFO, frame[1]);
    TEST_ASSERT_EQUAL_UINT16(0u, pil_get_u16_le(&frame[2]));
    TEST_ASSERT_EQUAL_HEX16(pil_crc16(PIL_CRC_INIT, &frame[1], 3u), pil_get_u16_le(&frame[4]));

    /* 4-byte float payload (e.g. OCV reply). */
    pil_put_f32_le(&frame[4], 3.30f);
    const size_t n4 = pil_frame_seal(frame, PIL_SYNC_RSP, (uint8_t)(PIL_CMD_OCV | PIL_RSP_BIT), 4u);
    TEST_ASSERT_EQUAL_UINT(PIL_FRAME_OVERHEAD + 4u, n4);
    TEST_ASSERT_EQUAL_HEX8(PIL_SYNC_RSP, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x90u, frame[1]);
    TEST_ASSERT_EQUAL_UINT16(4u, pil_get_u16_le(&frame[2]));
    TEST_ASSERT_EQUAL_FLOAT(3.30f, pil_get_f32_le(&frame[4]));
    TEST_ASSERT_EQUAL_HEX16(pil_crc16(PIL_CRC_INIT, &frame[1], 7u), pil_get_u16_le(&frame[8]));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_le_pack_unpack_roundtrip);
    RUN_TEST(test_crc16_check_value_and_streaming);
    RUN_TEST(test_frame_seal_empty_and_payload);
    return UNITY_END();
}

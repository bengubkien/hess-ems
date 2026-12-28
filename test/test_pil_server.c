/**
 * @file   test_pil_server.c
 * @brief  Host Unity tests for HAL-free pil_server via an in-memory mock transport.
 */
#include "costate_lut.h"
#include "costate_nn.h"
#include "ocv.h"
#include "params.h"
#include "pil_protocol.h"
#include "pil_server.h"
#include "pmp.h"
#include "unity.h"
#include "vec_io.h"
#include <math.h>
#include <string.h>

typedef struct {
    uint8_t rx_buf[PIL_MAX_FRAME];
    size_t rx_len;
    size_t rx_pos;

    uint8_t tx_buf[PIL_MAX_FRAME];
    size_t tx_len;

    uint32_t fake_cycles;
    uint32_t cycle_step;
    int irq_lock_count;
    int irq_unlock_count;
} mock_io_t;

void setUp(void) {}
void tearDown(void) {}

static bool mock_read(uint8_t *buf, uint16_t n, uint32_t timeout_ms, void *ctx)
{
    (void)timeout_ms;
    mock_io_t *io = (mock_io_t *)ctx;
    if (io->rx_pos + (size_t)n > io->rx_len) {
        return false;
    }
    memcpy(buf, &io->rx_buf[io->rx_pos], n);
    io->rx_pos += (size_t)n;
    return true;
}

static void mock_write(const uint8_t *buf, uint16_t n, void *ctx)
{
    mock_io_t *io = (mock_io_t *)ctx;
    TEST_ASSERT_TRUE(io->tx_len + (size_t)n <= sizeof io->tx_buf);
    memcpy(&io->tx_buf[io->tx_len], buf, n);
    io->tx_len += (size_t)n;
}

static uint32_t mock_cycles(void *ctx)
{
    mock_io_t *io    = (mock_io_t *)ctx;
    const uint32_t c = io->fake_cycles;
    io->fake_cycles += io->cycle_step;
    return c;
}

static void mock_lock(void *ctx)
{
    ((mock_io_t *)ctx)->irq_lock_count++;
}

static void mock_unlock(void *ctx)
{
    ((mock_io_t *)ctx)->irq_unlock_count++;
}

static size_t mock_info(char *buf, size_t n, void *ctx)
{
    (void)ctx;
    static const char msg[] = "hess-ems test-build\n";
    const size_t len        = (sizeof msg - 1u < n) ? (sizeof msg - 1u) : n;
    memcpy(buf, msg, len);
    return len;
}

static pil_platform_t make_platform(mock_io_t *io)
{
    memset(io, 0, sizeof *io);
    io->fake_cycles = 1000u;
    io->cycle_step  = 2750u;
    return (pil_platform_t){
        .read        = mock_read,
        .write       = mock_write,
        .cycles_now  = mock_cycles,
        .irq_lock    = mock_lock,
        .irq_unlock  = mock_unlock,
        .format_info = mock_info,
        .ctx         = io,
    };
}

/* Seal a request frame into io->rx_buf and advance past PIL_SYNC_REQ (as main.c does). */
static void load_request(mock_io_t *io, uint8_t cmd, const uint8_t *payload, uint16_t len)
{
    if (len > 0u) {
        memcpy(&io->rx_buf[4], payload, len);
    }
    io->rx_len = pil_frame_seal(io->rx_buf, PIL_SYNC_REQ, cmd, len);
    io->rx_pos = 1u; /* Caller already consumed PIL_SYNC_REQ. */
    io->tx_len = 0u;
}

/* Validate framing & CRC of the reply in io->tx_buf and return cmd + payload length. */
static void assert_valid_reply(const mock_io_t *io, uint8_t expect_cmd, uint16_t expect_len)
{
    TEST_ASSERT_EQUAL_UINT(PIL_FRAME_OVERHEAD + (size_t)expect_len, io->tx_len);
    TEST_ASSERT_EQUAL_HEX8(PIL_SYNC_RSP, io->tx_buf[0]);
    TEST_ASSERT_EQUAL_HEX8(expect_cmd, io->tx_buf[1]);
    TEST_ASSERT_EQUAL_UINT16(expect_len, pil_get_u16_le(&io->tx_buf[2]));

    const uint16_t crc_calc = pil_crc16(PIL_CRC_INIT, &io->tx_buf[1], 3u + (size_t)expect_len);
    const uint16_t crc_rx   = pil_get_u16_le(&io->tx_buf[4u + (size_t)expect_len]);
    TEST_ASSERT_EQUAL_HEX16(crc_calc, crc_rx);
}

static void test_info_ocv_lut_nn_commands(void)
{
    mock_io_t io;
    const pil_platform_t plat = make_platform(&io);

    /* INFO */
    load_request(&io, PIL_CMD_INFO, NULL, 0u);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_INFO | PIL_RSP_BIT), 20u);
    TEST_ASSERT_EQUAL_MEMORY("hess-ems test-build\n", &io.tx_buf[4], 20u);

    /* OCV */
    uint8_t p4[4];
    pil_put_f32_le(p4, 0.55f);
    load_request(&io, PIL_CMD_OCV, p4, 4u);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_OCV | PIL_RSP_BIT), 4u);
    TEST_ASSERT_TRUE(vec_bit_equal(ocv_cell(0.55f), pil_get_f32_le(&io.tx_buf[4])));

    /* LUT & NN */
    const float q[4] = {0.6f, 0.5f, 40.0f, 10.0f};
    uint8_t p16[16];
    for (int i = 0; i < 4; i++) {
        pil_put_f32_le(&p16[4 * i], q[i]);
    }

    load_request(&io, PIL_CMD_LUT, p16, 16u);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_LUT | PIL_RSP_BIT), 4u);
    TEST_ASSERT_TRUE(vec_bit_equal(costate_lut_eval(q, NULL), pil_get_f32_le(&io.tx_buf[4])));

    load_request(&io, PIL_CMD_NN, p16, 16u);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_NN | PIL_RSP_BIT), 4u);
    TEST_ASSERT_TRUE(vec_bit_equal(costate_nn_eval(q, NULL), pil_get_f32_le(&io.tx_buf[4])));
}

static void test_step_fast_and_want_h_and_timing(void)
{
    mock_io_t io;
    const pil_platform_t plat = make_platform(&io);
    const pmp_in_t in         = {0.6f, 0.5f, 40.0f, 40.0f, 35000.0f, 12.0f};

    uint8_t req[28];
    req[0] = 0u;              /* src = LUT */
    req[1] = PIL_STEP_WANT_H; /* request full 101-candidate H[] */
    req[2] = 0u;
    req[3] = 0u;
    pil_put_f32_le(&req[4], in.soc_bat);
    pil_put_f32_le(&req[8], in.soc_sc);
    pil_put_f32_le(&req[12], in.temp_bat);
    pil_put_f32_le(&req[16], in.t_env);
    pil_put_f32_le(&req[20], in.p_req);
    pil_put_f32_le(&req[24], in.f);

    load_request(&io, PIL_CMD_STEP, req, sizeof req);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_STEP | PIL_RSP_BIT), 20u + 4u * N_CAND);

    /* Verify exact match with direct pmp_step() call + mock cycle/IRQ hooks. */
    const costate_estimator_t est = costate_lut_estimator();
    pmp_out_t expect_out;
    float expect_h[N_CAND];
    pmp_step(&in, &est, &expect_out, expect_h);

    const uint8_t *const rsp = &io.tx_buf[4];
    TEST_ASSERT_EQUAL_INT32(expect_out.idx, (int32_t)pil_get_u32_le(&rsp[0]));
    TEST_ASSERT_EQUAL_INT32(0, (int32_t)pil_get_u32_le(&rsp[4]));
    TEST_ASSERT_TRUE(vec_bit_equal(expect_out.lambda_sc, pil_get_f32_le(&rsp[8])));
    TEST_ASSERT_TRUE(vec_bit_equal(expect_out.p_bat, pil_get_f32_le(&rsp[12])));
    TEST_ASSERT_EQUAL_UINT32(2750u, pil_get_u32_le(&rsp[16]));
    TEST_ASSERT_EQUAL_INT(1, io.irq_lock_count);
    TEST_ASSERT_EQUAL_INT(1, io.irq_unlock_count);

    for (int32_t j = 0; j < N_CAND; j++) {
        TEST_ASSERT_TRUE(vec_bit_equal(expect_h[j], pil_get_f32_le(&rsp[20 + 4 * j])));
    }

    /* NN step without H[] returns 20 bytes only. */
    req[0] = 1u; /* src = NN */
    req[1] = 0u; /* no H[] */
    load_request(&io, PIL_CMD_STEP, req, sizeof req);
    pil_serve(&plat);
    assert_valid_reply(&io, (uint8_t)(PIL_CMD_STEP | PIL_RSP_BIT), 20u);
    TEST_ASSERT_EQUAL_INT(2, io.irq_lock_count);
    TEST_ASSERT_EQUAL_INT(2, io.irq_unlock_count);
}

static void test_error_paths_and_timeout(void)
{
    mock_io_t io;
    const pil_platform_t plat = make_platform(&io);

    /* 1. Corrupted CRC -> PIL_ERR_CRC */
    uint8_t p4[4];
    pil_put_f32_le(p4, 0.5f);
    load_request(&io, PIL_CMD_OCV, p4, 4u);
    io.rx_buf[5] ^= 0xFFu;
    pil_serve(&plat);
    assert_valid_reply(&io, PIL_RSP_ERROR, 2u);
    TEST_ASSERT_EQUAL_HEX8(PIL_CMD_OCV, io.tx_buf[4]);
    TEST_ASSERT_EQUAL_UINT8(PIL_ERR_CRC, io.tx_buf[5]);

    /* 2. Payload > PIL_MAX_PAYLOAD -> PIL_ERR_LENGTH (before reading payload) */
    io.rx_buf[0] = PIL_SYNC_REQ;
    io.rx_buf[1] = PIL_CMD_INFO;
    pil_put_u16_le(&io.rx_buf[2], PIL_MAX_PAYLOAD + 1u);
    io.rx_len = 4u;
    io.rx_pos = 1u;
    io.tx_len = 0u;
    pil_serve(&plat);
    assert_valid_reply(&io, PIL_RSP_ERROR, 2u);
    TEST_ASSERT_EQUAL_HEX8(PIL_CMD_INFO, io.tx_buf[4]);
    TEST_ASSERT_EQUAL_UINT8(PIL_ERR_LENGTH, io.tx_buf[5]);

    /* 3. Wrong payload length for command -> PIL_ERR_LENGTH */
    load_request(&io, PIL_CMD_OCV, p4, 2u);
    pil_serve(&plat);
    assert_valid_reply(&io, PIL_RSP_ERROR, 2u);
    TEST_ASSERT_EQUAL_HEX8(PIL_CMD_OCV, io.tx_buf[4]);
    TEST_ASSERT_EQUAL_UINT8(PIL_ERR_LENGTH, io.tx_buf[5]);

    /* 4. Unknown command -> PIL_ERR_COMMAND */
    load_request(&io, 0x77u, NULL, 0u);
    pil_serve(&plat);
    assert_valid_reply(&io, PIL_RSP_ERROR, 2u);
    TEST_ASSERT_EQUAL_HEX8(0x77u, io.tx_buf[4]);
    TEST_ASSERT_EQUAL_UINT8(PIL_ERR_COMMAND, io.tx_buf[5]);

    /* 5. Invalid STEP co-state source -> PIL_ERR_ARGUMENT */
    uint8_t bad_step[28];
    memset(bad_step, 0, sizeof bad_step);
    bad_step[0] = 9u;
    load_request(&io, PIL_CMD_STEP, bad_step, sizeof bad_step);
    pil_serve(&plat);
    assert_valid_reply(&io, PIL_RSP_ERROR, 2u);
    TEST_ASSERT_EQUAL_HEX8(PIL_CMD_STEP, io.tx_buf[4]);
    TEST_ASSERT_EQUAL_UINT8(PIL_ERR_ARGUMENT, io.tx_buf[5]);

    /* 6. Truncated frame (timeout) -> silent return, zero TX bytes */
    load_request(&io, PIL_CMD_OCV, p4, 4u);
    io.rx_len = 5u; /* cuts off payload + CRC */
    pil_serve(&plat);
    TEST_ASSERT_EQUAL_UINT(0u, io.tx_len);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_info_ocv_lut_nn_commands);
    RUN_TEST(test_step_fast_and_want_h_and_timing);
    RUN_TEST(test_error_paths_and_timeout);
    return UNITY_END();
}

/**
 * @file   pil_server.c
 * @brief  HAL-free binary PIL command dispatcher and serializer.
 */
#include "pil_server.h"
#include "costate_lut.h"
#include "costate_nn.h"
#include "ocv.h"
#include "params.h"
#include "pil_protocol.h"
#include "pmp.h"
#include <string.h>

/* ---- Private constants --------------------------------------------------- */

#define PIL_READ_TIMEOUT_MS 50u
#define PIL_HDR_BYTES       3u  /* cmd(1) + len(2) following PIL_SYNC_REQ      */
#define PIL_PAYLOAD_AT      4u  /* Payload starts after sync(1)+cmd(1)+len(2)  */
#define PIL_STEP_REQ_LEN    28u /* src(1)+flags(1)+rsv(2)+in[6](24)            */
#define PIL_STEP_RSP_LEN    20u /* idx(4)+fb(4)+lambda(4)+p_bat(4)+cycles(4)   */

_Static_assert(PIL_STEP_RSP_LEN + (4u * (size_t)N_CAND) <= PIL_MAX_PAYLOAD,
               "STEP reply with full Hamiltonian must fit PIL_MAX_PAYLOAD");

/* ---- Private state ------------------------------------------------------- */

/* Static I/O and diagnostic buffers (zero heap allocation). */
static uint8_t g_rx[PIL_MAX_PAYLOAD + 2u];
static uint8_t g_tx[PIL_MAX_FRAME];
static float g_h[N_CAND];

/* ---- Private helpers ----------------------------------------------------- */

/* Seal payload already placed at g_tx[PIL_PAYLOAD_AT..] and transmit it. */
static void send_reply(const pil_platform_t *plat, uint8_t cmd, uint16_t len)
{
    const size_t total = pil_frame_seal(g_tx, PIL_SYNC_RSP, cmd, len);
    plat->write(g_tx, (uint16_t)total, plat->ctx);
}

static void send_error(const pil_platform_t *plat, uint8_t req_cmd, pil_err_t code)
{
    g_tx[PIL_PAYLOAD_AT]      = req_cmd;
    g_tx[PIL_PAYLOAD_AT + 1u] = (uint8_t)code;
    send_reply(plat, PIL_RSP_ERROR, 2u);
}

static void send_float(const pil_platform_t *plat, uint8_t cmd, float val)
{
    pil_put_f32_le(&g_tx[PIL_PAYLOAD_AT], val);
    send_reply(plat, (uint8_t)(cmd | PIL_RSP_BIT), 4u);
}

static void handle_info(const pil_platform_t *plat, uint16_t len)
{
    if (len != 0u) {
        send_error(plat, PIL_CMD_INFO, PIL_ERR_LENGTH);
        return;
    }

    size_t n = 0u;
    if (plat->format_info != NULL) {
        n = plat->format_info((char *)&g_tx[PIL_PAYLOAD_AT], PIL_MAX_PAYLOAD, plat->ctx);
        if (n > PIL_MAX_PAYLOAD) {
            n = PIL_MAX_PAYLOAD;
        }
    }
    send_reply(plat, (uint8_t)(PIL_CMD_INFO | PIL_RSP_BIT), (uint16_t)n);
}

static void handle_ocv(const pil_platform_t *plat, const uint8_t *rx, uint16_t len)
{
    if (len != 4u) {
        send_error(plat, PIL_CMD_OCV, PIL_ERR_LENGTH);
        return;
    }
    const float soc = pil_get_f32_le(rx);
    send_float(plat, PIL_CMD_OCV, ocv_cell(soc));
}

static void handle_costate(const pil_platform_t *plat, uint8_t cmd, const uint8_t *rx, uint16_t len)
{
    if (len != 16u) {
        send_error(plat, cmd, PIL_ERR_LENGTH);
        return;
    }

    float q[4];
    for (int i = 0; i < 4; i++) {
        q[i] = pil_get_f32_le(&rx[4 * i]);
    }

    const float lam = (cmd == PIL_CMD_LUT) ? costate_lut_eval(q, NULL) : costate_nn_eval(q, NULL);
    send_float(plat, cmd, lam);
}

static void handle_step(const pil_platform_t *plat, const uint8_t *rx, uint16_t len)
{
    if (len != PIL_STEP_REQ_LEN) {
        send_error(plat, PIL_CMD_STEP, PIL_ERR_LENGTH);
        return;
    }

    const uint8_t src   = rx[0];
    const uint8_t flags = rx[1];
    if (src != 0u && src != 1u) {
        send_error(plat, PIL_CMD_STEP, PIL_ERR_ARGUMENT);
        return;
    }

    const costate_estimator_t est = (src == 0u) ? costate_lut_estimator() : costate_nn_estimator();
    const pmp_in_t in             = {
                    .soc_bat  = pil_get_f32_le(&rx[4]),
                    .soc_sc   = pil_get_f32_le(&rx[8]),
                    .temp_bat = pil_get_f32_le(&rx[12]),
                    .t_env    = pil_get_f32_le(&rx[16]),
                    .p_req    = pil_get_f32_le(&rx[20]),
                    .f        = pil_get_f32_le(&rx[24]),
    };

    pmp_out_t out;

    /* Timed production call: fast O(log N) path (h = NULL) with interrupts masked. */
    if (plat->irq_lock != NULL) {
        plat->irq_lock(plat->ctx);
    }
    const uint32_t t0 = (plat->cycles_now != NULL) ? plat->cycles_now(plat->ctx) : 0u;
    pmp_step(&in, &est, &out, NULL);
    const uint32_t t1 = (plat->cycles_now != NULL) ? plat->cycles_now(plat->ctx) : 0u;
    if (plat->irq_unlock != NULL) {
        plat->irq_unlock(plat->ctx);
    }

    const bool want_h = (flags & PIL_STEP_WANT_H) != 0u;
    if (want_h) {
        /* Second, untimed exhaustive call fills g_h[] and must agree with the fast path. */
        pmp_out_t out2;
        pmp_step(&in, &est, &out2, g_h);
        if (out2.idx != out.idx || out2.status != out.status ||
            memcmp(&out2.lambda_sc, &out.lambda_sc, sizeof out.lambda_sc) != 0 ||
            memcmp(&out2.p_bat, &out.p_bat, sizeof out.p_bat) != 0) {
            send_error(plat, PIL_CMD_STEP, PIL_ERR_INCONSISTENT);
            return;
        }
    }

    /* Serialize 20-byte reply header in explicit little-endian order. */
    uint8_t *const dst      = &g_tx[PIL_PAYLOAD_AT];
    const uint32_t fallback = (out.status == PMP_OK) ? 0u : 1u;

    pil_put_u32_le(&dst[0], (uint32_t)out.idx);
    pil_put_u32_le(&dst[4], fallback);
    pil_put_f32_le(&dst[8], out.lambda_sc);
    pil_put_f32_le(&dst[12], out.p_bat);
    pil_put_u32_le(&dst[16], t1 - t0);

    uint16_t out_len = PIL_STEP_RSP_LEN;
    if (want_h) {
        for (int32_t j = 0; j < N_CAND; j++) {
            pil_put_f32_le(&dst[PIL_STEP_RSP_LEN + (4u * (size_t)j)], g_h[j]);
        }
        out_len = (uint16_t)(PIL_STEP_RSP_LEN + (4u * (size_t)N_CAND));
    }

    send_reply(plat, (uint8_t)(PIL_CMD_STEP | PIL_RSP_BIT), out_len);
}

/* ---- Public functions ---------------------------------------------------- */

void pil_serve(const pil_platform_t *plat)
{
    if (plat == NULL || plat->read == NULL || plat->write == NULL) {
        return;
    }

    uint8_t hdr[PIL_HDR_BYTES];
    if (!plat->read(hdr, (uint16_t)sizeof hdr, PIL_READ_TIMEOUT_MS, plat->ctx)) {
        return;
    }

    const uint8_t cmd  = hdr[0];
    const uint16_t len = pil_get_u16_le(&hdr[1]);
    if (len > PIL_MAX_PAYLOAD) {
        send_error(plat, cmd, PIL_ERR_LENGTH);
        return;
    }

    if (!plat->read(g_rx, (uint16_t)(len + 2u), PIL_READ_TIMEOUT_MS, plat->ctx)) {
        return;
    }

    /* Verify streaming CRC-16 over [cmd, len, payload]. */
    uint16_t crc = pil_crc16(PIL_CRC_INIT, hdr, sizeof hdr);
    crc          = pil_crc16(crc, g_rx, len);
    if (crc != pil_get_u16_le(&g_rx[len])) {
        send_error(plat, cmd, PIL_ERR_CRC);
        return;
    }

    switch (cmd) {
    case PIL_CMD_INFO:
        handle_info(plat, len);
        break;
    case PIL_CMD_OCV:
        handle_ocv(plat, g_rx, len);
        break;
    case PIL_CMD_LUT:
    case PIL_CMD_NN:
        handle_costate(plat, cmd, g_rx, len);
        break;
    case PIL_CMD_STEP:
        handle_step(plat, g_rx, len);
        break;
    default:
        send_error(plat, cmd, PIL_ERR_COMMAND);
        break;
    }
}

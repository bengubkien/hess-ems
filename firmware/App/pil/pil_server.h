/**
 * @file   pil_server.h
 * @brief  HAL-independent binary PIL request/response server.
 *
 * All platform operations (byte I/O, DWT cycle counter, IRQ masking, and build
 * info formatting) are injected through pil_platform_t so the entire server
 * builds and unit-tests unchanged on both PC and STM32G474RE.
 */
#ifndef PIL_SERVER_H
#define PIL_SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- Public types -------------------------------------------------------- */

/**
 * @brief  Platform callback table injected into pil_serve().
 *
 * @note   read and write must be non-NULL. Optional callbacks may be NULL.
 */
typedef struct {
    /** Read exactly n bytes within timeout_ms total; return true on success. */
    bool (*read)(uint8_t *buf, uint16_t n, uint32_t timeout_ms, void *ctx);

    /** Transmit n bytes, blocking until all bytes are sent. */
    void (*write)(const uint8_t *buf, uint16_t n, void *ctx);

    /** Return current monotonic cycle counter (optional; 0 if NULL). */
    uint32_t (*cycles_now)(void *ctx);

    /** Disable interrupts around timed pmp_step() calls (optional; may be NULL). */
    void (*irq_lock)(void *ctx);

    /** Re-enable interrupts after timed pmp_step() calls (optional; may be NULL). */
    void (*irq_unlock)(void *ctx);

    /** Format ASCII build/clock metadata into buf[0..n-1]; return length (optional). */
    size_t (*format_info)(char *buf, size_t n, void *ctx);

    /** Opaque caller context forwarded to every callback (may be NULL). */
    void *ctx;
} pil_platform_t;

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Serve one binary PIL request immediately after receiving PIL_SYNC_REQ.
 *
 * Reads header, payload, and CRC with a 50 ms per-read timeout. Returns without
 * replying on read timeout; otherwise writes exactly one reply or error frame.
 *
 * @param  plat  Platform callback table (must have non-NULL read and write).
 */
void pil_serve(const pil_platform_t *plat);

#endif /* PIL_SERVER_H */

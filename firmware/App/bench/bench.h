/**
 * @file   bench.h
 * @brief  On-target DWT cycle benchmark and build metadata reporting.
 *
 * Depends only on CMSIS (DWT->CYCCNT, FLASH->ACR) and a text write callback.
 * Every text command ends with a line "END\n".
 */
#ifndef BENCH_H
#define BENCH_H

#include <stddef.h>

/* ---- Public constants ---------------------------------------------------- */

/** Maximum buffer needed for bench_format_info() output. */
#define BENCH_INFO_MAX 512u

/* ---- Public types -------------------------------------------------------- */

/** @brief Blocking text output callback used by bench text commands. */
typedef void (*bench_write_fn)(const char *s, size_t n);

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Format build variant, flags, git rev, clock, and FLASH_ACR into buf.
 *
 * @param  buf  Destination character buffer.
 * @param  n    Capacity of @p buf in bytes (including NUL terminator).
 * @return      Bytes written (excluding trailing NUL).
 */
size_t bench_format_info(char *buf, size_t n);

/** @brief Send build/clock metadata followed by "END\n". */
void bench_info(bench_write_fn w);

/** @brief Run 256-state MATLAB parity check and per-piece DWT cycle benchmark. */
void bench_run(bench_write_fn w);

/** @brief Send current DWT->CYCCNT followed by "END\n" (host clock check). */
void bench_cycles(bench_write_fn w);

#endif /* BENCH_H */

/**
 * @file   bench.c
 * @brief  On-target DWT cycle benchmark and 256-state parity self-check.
 */
#include "bench.h"
#include "bench_data.h"
#include "costate_lut.h"
#include "costate_nn.h"
#include "fast_math.h"
#include "ocv.h"
#include "params.h"
#include "pmp.h"
#include "stm32g4xx.h"
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Build metadata header written automatically by firmware/Makefile. */
#if defined(__has_include)
#if __has_include("build_info.h")
#include "build_info.h"
#endif
#endif

#ifndef EMS_VARIANT
#define EMS_VARIANT 0
#endif
#ifndef EMS_CFLAGS
#define EMS_CFLAGS "not set"
#endif
#ifndef EMS_GIT
#define EMS_GIT "not set"
#endif

/* ---- Private constants --------------------------------------------------- */

#define BENCH_PASSES       5
#define BENCH_MAX_MISMATCH 5

_Static_assert(sizeof(pmp_in_t) == sizeof(((bench_case_t *)0)->in),
               "pmp_in_t must match bench_case_t.in layout");

/* ---- Private types ------------------------------------------------------- */

typedef struct {
    uint32_t first;
    uint32_t min;
    uint32_t max;
    uint32_t n;
    uint64_t sum;
} bench_stat_t;

typedef struct {
    int32_t state;
    int32_t want_idx;
    int32_t want_fb;
    int32_t got_idx;
    int32_t got_fb;
} bench_mismatch_t;

/* ---- Private state ------------------------------------------------------- */

/* Inputs live in RAM, mirroring real runtime state measurements. */
static pmp_in_t g_in[BENCH_N];
static float g_q[BENCH_N][4];
static float g_arg[BENCH_N];

/* Volatile sinks stop the optimizer from dead-code-eliminating timed calls. */
static volatile float g_sink_f;
static volatile int32_t g_sink_i;

/* ---- Private helpers ----------------------------------------------------- */

static void put_str(bench_write_fn w, const char *s)
{
    w(s, strlen(s));
}

static void __attribute__((format(printf, 2, 3))) putf(bench_write_fn w, const char *fmt, ...)
{
    char buf[160];
    va_list ap;

    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > (int)sizeof buf - 1) {
        n = (int)sizeof buf - 1;
    }
    if (n > 0) {
        w(buf, (size_t)n);
    }
}

static void __attribute__((format(printf, 4, 5)))
info_add(char *buf, size_t n, size_t *len, const char *fmt, ...)
{
    va_list ap;

    if (*len + 1u >= n) {
        return;
    }
    va_start(ap, fmt);
    const int r = vsnprintf(buf + *len, n - *len, fmt, ap);
    va_end(ap);
    if (r > 0) {
        *len = ((size_t)r < n - *len) ? *len + (size_t)r : n - 1u;
    }
}

static void load_states(void)
{
    for (int i = 0; i < BENCH_N; i++) {
        memcpy(&g_in[i], bench_cases[i].in, sizeof g_in[i]);
        const float raw[4] = {g_in[i].soc_bat, g_in[i].soc_sc, g_in[i].temp_bat, g_in[i].f};
        for (int d = 0; d < 4; d++) {
            g_q[i][d] = fast_clampf(raw[d], in_lo[d], in_hi[d]);
        }
    }
}

static uint32_t check_source(bench_write_fn w, const costate_estimator_t *est, int use_lut,
                             const char *name)
{
    bench_mismatch_t first[BENCH_MAX_MISMATCH];
    uint32_t bad = 0u;

    for (int i = 0; i < BENCH_N; i++) {
        const bench_case_t *b = &bench_cases[i];
        const int32_t want    = use_lut ? b->idx_lut : b->idx_nn;
        pmp_out_t out;

        pmp_step(&g_in[i], est, &out, NULL);
        const int32_t got_fb = (out.status == PMP_OK) ? 0 : 1;
        if (out.idx != want || got_fb != b->fallback) {
            if (bad < BENCH_MAX_MISMATCH) {
                first[bad] = (bench_mismatch_t){i, want, b->fallback, out.idx, got_fb};
            }
            bad++;
        }
    }

    putf(w, "check_%s mismatches=%lu of %d\n", name, (unsigned long)bad, BENCH_N);
    for (uint32_t k = 0; k < bad && k < BENCH_MAX_MISMATCH; k++) {
        putf(w, "mismatch src=%s state=%ld expected idx=%ld fb=%ld got idx=%ld fb=%ld\n", name,
             (long)first[k].state, (long)first[k].want_idx, (long)first[k].want_fb,
             (long)first[k].got_idx, (long)first[k].got_fb);
    }
    return bad;
}

static void stat_add(bench_stat_t *st, uint32_t cyc)
{
    if (st->n == 0u) {
        st->first = cyc;
        st->min   = cyc;
        st->max   = cyc;
    } else {
        if (cyc < st->min) {
            st->min = cyc;
        }
        if (cyc > st->max) {
            st->max = cyc;
        }
    }
    st->sum += cyc;
    st->n++;
}

static void print_row(bench_write_fn w, const char *piece, uint32_t pf, const bench_stat_t *st)
{
    const uint32_t mean_x10 = (uint32_t)((10u * st->sum + st->n / 2u) / st->n);
    putf(w, "%s,%lu,%lu,%lu,%lu,%lu,%lu\n", piece, (unsigned long)pf, (unsigned long)st->n,
         (unsigned long)st->first, (unsigned long)st->min, (unsigned long)mean_x10,
         (unsigned long)st->max);
}

/* Flush Flash I-cache and D-cache so each piece's first call starts cold. */
static void cache_reset(void)
{
    const uint32_t acr = FLASH->ACR;
    FLASH->ACR         = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
    FLASH->ACR        |= FLASH_ACR_ICRST | FLASH_ACR_DCRST;
    FLASH->ACR        &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
    FLASH->ACR         = acr;
}

/* Time one call between two DWT->CYCCNT reads with IRQs masked. */
#define TIME_ONE(cyc, pre, ...)                                                                    \
    do {                                                                                           \
        pre;                                                                                       \
        __disable_irq();                                                                           \
        const uint32_t t0 = DWT->CYCCNT;                                                           \
        __VA_ARGS__;                                                                               \
        const uint32_t t1 = DWT->CYCCNT;                                                           \
        __enable_irq();                                                                            \
        (cyc) = t1 - t0;                                                                           \
    } while (0)

#define PIECE(name, pre, ...)                                                                      \
    do {                                                                                           \
        bench_stat_t st = {0};                                                                     \
        cache_reset();                                                                             \
        for (int pass = 0; pass < BENCH_PASSES; pass++) {                                          \
            for (int i = 0; i < BENCH_N; i++) {                                                    \
                uint32_t cyc;                                                                      \
                TIME_ONE(cyc, pre, __VA_ARGS__);                                                   \
                stat_add(&st, cyc);                                                                \
            }                                                                                      \
        }                                                                                          \
        print_row(w, name, pf, &st);                                                               \
    } while (0)

#define PIECE_F(name, arg_expr, ...)                                                               \
    do {                                                                                           \
        for (int k = 0; k < BENCH_N; k++) {                                                        \
            const pmp_in_t *s = &g_in[k];                                                          \
            g_arg[k]          = (arg_expr);                                                        \
        }                                                                                          \
        PIECE(name, const volatile float *pa = &g_arg[i], const float x = *pa;                     \
              g_sink_f = __VA_ARGS__);                                                             \
    } while (0)

static void run_table(bench_write_fn w, uint32_t pf)
{
    const costate_estimator_t est_lut = costate_lut_estimator();
    const costate_estimator_t est_nn  = costate_nn_estimator();
    pmp_out_t out;

    FLASH->ACR = pf ? (FLASH->ACR | FLASH_ACR_PRFTEN) : (FLASH->ACR & ~FLASH_ACR_PRFTEN);

    PIECE("overhead", (void)0, (void)0);
    PIECE_F("sqrtf", s->soc_sc, sqrtf(x));
    PIECE_F("fast_expf", 0.13f * (s->temp_bat - 25.0f), fast_expf(x));
    PIECE_F("fast_tanhf", (s->soc_bat - 0.5f) * 6.0f, fast_tanhf(x));
    PIECE_F("fast_sinhf", s->f / 30.0f, fast_sinhf(x));
    PIECE_F("ocv", s->soc_bat, ocv_cell(x));

    PIECE("lut", const float *volatile pq = g_q[i], const float *q = pq;
          g_sink_f = costate_lut_eval(q, NULL));
    PIECE("nn", const float *volatile pq = g_q[i], const float *q = pq;
          g_sink_f = costate_nn_eval(q, NULL));

    PIECE("step_lut", const pmp_in_t *volatile pi = &g_in[i], const pmp_in_t *p = pi;
          pmp_step(p, &est_lut, &out, NULL); g_sink_i = out.idx);
    PIECE("step_nn", const pmp_in_t *volatile pi = &g_in[i], const pmp_in_t *p = pi;
          pmp_step(p, &est_nn, &out, NULL); g_sink_i = out.idx);
}

/* ---- Public functions ---------------------------------------------------- */

size_t bench_format_info(char *buf, size_t n)
{
    const uint32_t acr = FLASH->ACR;
    size_t len         = 0u;

    if (n == 0u) {
        return 0u;
    }
    buf[0] = '\0';
    info_add(buf, n, &len, "variant=%d\n", (int)EMS_VARIANT);
    info_add(buf, n, &len, "cflags=%s\n", EMS_CFLAGS);
    info_add(buf, n, &len, "git=%s\n", EMS_GIT);
    info_add(buf, n, &len, "compiler=%s\n", __VERSION__);
    info_add(buf, n, &len, "SystemCoreClock=%lu\n", (unsigned long)SystemCoreClock);
    info_add(buf, n, &len, "FLASH_ACR=0x%08lX latency=%lu PRFTEN=%lu ICEN=%lu DCEN=%lu\n",
             (unsigned long)acr, (unsigned long)(acr & FLASH_ACR_LATENCY_Msk),
             (unsigned long)!!(acr & FLASH_ACR_PRFTEN), (unsigned long)!!(acr & FLASH_ACR_ICEN),
             (unsigned long)!!(acr & FLASH_ACR_DCEN));
    return len;
}

void bench_info(bench_write_fn w)
{
    char buf[BENCH_INFO_MAX];
    const size_t n = bench_format_info(buf, sizeof buf);
    w(buf, n);
    put_str(w, "END\n");
}

void bench_cycles(bench_write_fn w)
{
    putf(w, "cyccnt=%lu\n", (unsigned long)DWT->CYCCNT);
    put_str(w, "END\n");
}

void bench_run(bench_write_fn w)
{
    const uint32_t acr0               = FLASH->ACR;
    const costate_estimator_t est_lut = costate_lut_estimator();
    const costate_estimator_t est_nn  = costate_nn_estimator();

    char info[BENCH_INFO_MAX];
    w(info, bench_format_info(info, sizeof info));

    load_states();
    check_source(w, &est_lut, 1, "lut");
    check_source(w, &est_nn, 0, "nn");

    put_str(w, "piece,prefetch,n,first,min,mean_x10,max\n");
    run_table(w, 0u);
    run_table(w, 1u);

    FLASH->ACR = acr0;
    put_str(w, "END\n");
}

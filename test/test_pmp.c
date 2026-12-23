/**
 * @file   test_pmp.c
 * @brief  Unity tests for DA-PMP optimizer against 9,350 MATLAB vectors and edge cases.
 */
#include "costate_lut.h"
#include "costate_nn.h"
#include "params.h"
#include "pmp.h"
#include "unity.h"
#include "vec_io.h"
#include "vectors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define N_KINDS         4
#define MAX_HARD_PRINTS 15

typedef struct {
    size_t records;
    size_t exact;
    size_t near_tie;
    size_t fallback;
    size_t h_pairs;
    size_t mask_mismatch;
    size_t fast_mismatch;
    float max_h_rel;
    float max_lam_err;
} kind_stats_t;

static const char *const kind_name[N_KINDS] = {"US06", "LA92", "random", "edge"};

void setUp(void) {}
void tearDown(void) {}

static float mock_const_costate(const float q[4], void *ctx)
{
    (void)q;
    return *(const float *)ctx;
}

static void run_step_vectors(const char *name, const char *path, const costate_estimator_t *est,
                             float lam_tol)
{
    step_vec_t *vec = NULL;
    const size_t n  = vec_load(path, sizeof(step_vec_t), (void **)&vec);
    kind_stats_t st[N_KINDS];
    float h[N_CAND];
    float peak  = 0.0f;
    size_t hard = 0;

    memset(st, 0, sizeof st);
    for (size_t i = 0; i < n; i++) {
        peak = fmaxf(peak, fabsf(vec[i].lambda));
    }
    TEST_ASSERT_TRUE_MESSAGE(peak > 0.0f, "Peak co-state in vector file is zero");

    for (size_t i = 0; i < n; i++) {
        const step_vec_t *m = &vec[i];
        kind_stats_t *s     = &st[m->kind];
        const pmp_in_t in   = {
              .soc_bat  = m->in[0],
              .soc_sc   = m->in[1],
              .temp_bat = m->in[2],
              .t_env    = m->in[3],
              .p_req    = m->in[4],
              .f        = m->in[5],
        };
        pmp_out_t out;
        pmp_out_t out_fast;
        const pmp_status_t ret      = pmp_step(&in, est, &out, h);
        const pmp_status_t ret_fast = pmp_step(&in, est, &out_fast, NULL);

        s->records++;
        if (ret != out.status || ret_fast != out_fast.status) {
            hard++;
        }

        /* Differential check: fast O(log N) path (h == NULL) must match exhaustive 100%. */
        if (out_fast.idx != out.idx || out_fast.status != out.status ||
            !vec_bit_equal(out_fast.p_bat, out.p_bat) ||
            !vec_bit_equal(out_fast.lambda_sc, out.lambda_sc)) {
            s->fast_mismatch++;
            if (hard < MAX_HARD_PRINTS) {
                printf("  HARD FAIL %s[%zu] (%s): fast (idx=%d st=%d) != exhaustive (idx=%d st=%d)\n",
                       name, i, kind_name[m->kind], (int)out_fast.idx, (int)out_fast.status,
                       (int)out.idx, (int)out.status);
            }
            hard++;
        }

        const int32_t got_fb = (out.status == PMP_FALLBACK) ? 1 : 0;
        s->fallback += (size_t)got_fb;
        if (got_fb != m->fallback || out.status == PMP_ERR_BAD_INPUT) {
            if (hard < MAX_HARD_PRINTS) {
                printf("  HARD FAIL %s[%zu]: status=%d expected fb=%d\n", name, i, (int)out.status,
                       (int)m->fallback);
            }
            hard++;
        }

        if (out.idx == m->idx) {
            s->exact++;
        } else {
            const float h_c = m->h[out.idx];
            const float h_m = m->h[m->idx];
            if (isfinite(h_c) && fabsf(h_c - h_m) <= 1e-6f * fmaxf(1.0f, fabsf(h_m))) {
                s->near_tie++;
            } else {
                if (hard < MAX_HARD_PRINTS) {
                    printf("  HARD FAIL %s[%zu] (%s): idx=%d vs MATLAB %d (H %.9g vs %.9g)\n",
                           name, i, kind_name[m->kind], (int)out.idx, (int)m->idx, (double)h_c,
                           (double)h_m);
                }
                hard++;
            }
        }

        if (!vec_bit_equal(out.p_bat, u_candidate[out.idx])) {
            hard++;
        }

        const float lam_err = fabsf(out.lambda_sc - m->lambda);
        s->max_lam_err      = fmaxf(s->max_lam_err, lam_err / peak);
        if (!(lam_err <= lam_tol * peak)) {
            if (hard < MAX_HARD_PRINTS) {
                printf("  HARD FAIL %s[%zu]: lambda %.9g vs %.9g\n", name, i,
                       (double)out.lambda_sc, (double)m->lambda);
            }
            hard++;
        }

        for (int32_t j = 0; j < N_CAND; j++) {
            const float c     = h[j];
            const float mj    = m->h[j];
            const int fin_c   = isfinite(c) != 0;
            const int fin_m   = isfinite(mj) != 0;

            if (isnan(c) || isnan(mj)) {
                hard++;
            } else if (fin_c && fin_m) {
                const float err      = fabsf(c - mj);
                const float p_s      = in.p_req - u_candidate[j];
                const float ds_bound = 2.0f * fabsf(p_s) * INV_ETA * INV_E_SC;
                /*
                 * Forward error bound: H = L + lambda*d_s can cancel when L and
                 * lambda*d_s are large with opposite signs, so 1 ULP of rounding
                 * scales with |H| + |lambda*d_s|, not just the post-cancellation |H|.
                 */
                const float term_scale = 1.0f + fabsf(mj) + fabsf(m->lambda) * ds_bound;
                const float h_tol      = 1e-5f * term_scale + lam_err * ds_bound;

                s->h_pairs++;
                s->max_h_rel = fmaxf(s->max_h_rel, err / (1.0f + fabsf(mj)));
                if (!(err <= h_tol)) {
                    if (hard < MAX_HARD_PRINTS) {
                        printf("  HARD FAIL %s[%zu] H[%d]: %.9g vs %.9g\n", name, i, (int)j,
                               (double)c, (double)mj);
                    }
                    hard++;
                }
            } else if (fin_c != fin_m) {
                s->mask_mismatch++;
                if (j == out.idx || j == m->idx) {
                    hard++;
                }
            }
        }
    }

    for (int k = 0; k < N_KINDS; k++) {
        const kind_stats_t *s = &st[k];
        printf("  %s %-6s: %4zu recs, %4zu exact, %zu fast-diff, %2zu fb, "
               "max H rel %.3e, mask %zu, max lam %.3e\n",
               name, kind_name[k], s->records, s->exact, s->fast_mismatch, s->fallback,
               (double)s->max_h_rel, s->mask_mismatch, (double)s->max_lam_err);
    }

    free(vec);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0u, (unsigned int)hard, "Hard failures in PMP vector check");
}

static void test_pmp_lut_vectors(void)
{
    const costate_estimator_t est = costate_lut_estimator();
    run_step_vectors("step_lut", "data/step_lut.bin", &est, 1e-6f);
}

static void test_pmp_nn_vectors(void)
{
    const costate_estimator_t est = costate_nn_estimator();
    run_step_vectors("step_nn ", "data/step_nn.bin", &est, 1e-5f);
}

static void test_pmp_mock_costate_and_bad_inputs(void)
{
    float mock_lam                = -50000.0f;
    const costate_estimator_t est = {.eval = mock_const_costate, .ctx = &mock_lam};
    const pmp_in_t valid          = {0.6f, 0.5f, 40.0f, 40.0f, 20000.0f, 10.0f};
    pmp_out_t out;
    float h[N_CAND];

    /* Mock estimator plugs in cleanly without LUT or NN. */
    TEST_ASSERT_EQUAL_INT(PMP_OK, pmp_step(&valid, &est, &out, NULL));
    TEST_ASSERT_EQUAL_FLOAT(mock_lam, out.lambda_sc);
    TEST_ASSERT_TRUE(out.idx >= 0 && out.idx < N_CAND);

    /* NULL pointer guards. */
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(NULL, &est, &out, NULL));
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(&valid, NULL, &out, NULL));
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(&valid, &est, NULL, NULL));

    /* Non-finite demand returns safe near-zero command and fills h with INFINITY. */
    pmp_in_t bad_req = valid;
    bad_req.p_req    = NAN;
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(&bad_req, &est, &out, h));
    TEST_ASSERT_EQUAL_INT32(33, out.idx);
    TEST_ASSERT_EQUAL_FLOAT(-500.0f, out.p_bat);
    TEST_ASSERT_TRUE(isinf(h[0]) && isinf(h[N_CAND - 1]));

    /* Non-finite temperature or Inf SoC also caught cleanly. */
    pmp_in_t bad_temp = valid;
    bad_temp.temp_bat = NAN;
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(&bad_temp, &est, &out, NULL));

    pmp_in_t bad_soc = valid;
    bad_soc.soc_sc   = INFINITY;
    TEST_ASSERT_EQUAL_INT(PMP_ERR_BAD_INPUT, pmp_step(&bad_soc, &est, &out, NULL));

    /* Exact midpoint fallback tie (-49250 W between u[0]=-50000 and u[1]=-48500) picks lower idx. */
    const pmp_in_t tie_fb = {0.6f, 0.01f, 40.0f, 40.0f, -49250.0f, 0.0f};
    pmp_out_t out_ex;
    TEST_ASSERT_EQUAL_INT(PMP_FALLBACK, pmp_step(&tie_fb, &est, &out, NULL));
    TEST_ASSERT_EQUAL_INT(PMP_FALLBACK, pmp_step(&tie_fb, &est, &out_ex, h));
    TEST_ASSERT_EQUAL_INT32(0, out.idx);
    TEST_ASSERT_EQUAL_INT32(out_ex.idx, out.idx);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pmp_lut_vectors);
    RUN_TEST(test_pmp_nn_vectors);
    RUN_TEST(test_pmp_mock_costate_and_bad_inputs);
    return UNITY_END();
}

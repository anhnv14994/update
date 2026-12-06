#include "abl_lite.h"

#include <math.h>
#include <string.h>

#define ABL_PI 3.14159265358979f

static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline uint32_t f2q(float v)
{
    uint32_t q;
    memcpy(&q, &v, sizeof q);
    return q;
}

static inline float q2f(uint32_t q)
{
    float v;
    memcpy(&v, &q, sizeof v);
    return v;
}

static inline float bq(float x, const abl_lite_bq_t *c, abl_lite_bqs_t *s)
{
    const float y = c->b0 * x + s->z1;
    s->z1 = c->b1 * x - c->a1 * y + s->z2;
    s->z2 = c->b2 * x - c->a2 * y;
    return y;
}

static void sanitize(abl_lite_config_t *c)
{
    if (!isfinite(c->split_hz)) c->split_hz = 150.0f;
    if (!isfinite(c->threshold_dbfs)) c->threshold_dbfs = -12.0f;
    if (!isfinite(c->release_ms)) c->release_ms = 300.0f;
    if (!isfinite(c->hold_ms)) c->hold_ms = 20.0f;
    if (!isfinite(c->rms_limit_dbfs)) c->rms_limit_dbfs = -20.0f;
    if (!isfinite(c->rms_window_s)) c->rms_window_s = 2.0f;
    c->split_hz = clampf(c->split_hz, 80.0f, 300.0f);
    c->threshold_dbfs = clampf(c->threshold_dbfs, -40.0f, 0.0f);
    c->release_ms = clampf(c->release_ms, 50.0f, 2000.0f);
    c->hold_ms = clampf(c->hold_ms, 0.0f, 100.0f);
    c->rms_limit_dbfs = clampf(c->rms_limit_dbfs, -40.0f, 0.0f);
    c->rms_window_s = clampf(c->rms_window_s, 0.5f, 10.0f);
}

void abl_lite_default_config(abl_lite_config_t *cfg)
{
    if (!cfg)
        return;
    memset(cfg, 0, sizeof *cfg);
    cfg->enabled = false;
    cfg->split_hz = 150.0f;
    cfg->threshold_dbfs = -12.0f;
    cfg->release_ms = 300.0f;
    cfg->hold_ms = 20.0f;
    cfg->rms_limit_enabled = false;
    cfg->rms_limit_dbfs = -20.0f;
    cfg->rms_window_s = 2.0f;
}

void abl_lite_reset(abl_lite_t *s)
{
    if (!s)
        return;
    s->primed = false;
    memset(s->lp1, 0, sizeof s->lp1);
    memset(s->lp2, 0, sizeof s->lp2);
    memset(s->hp1, 0, sizeof s->hp1);
    memset(s->hp2, 0, sizeof s->hp2);
    memset(s->dl_h, 0, sizeof s->dl_h);
    memset(s->dl_l, 0, sizeof s->dl_l);
    s->wpos = 0;
    s->dq_head = s->dq_count = s->tick = 0;
    s->env = 1.0f;
    s->hold = 0;
    s->ms = 0.0f;
    s->g_rms = 1.0f;
}

static void apply_config(abl_lite_t *s, const abl_lite_config_t *c)
{
    const abl_lite_config_t previous = s->cfg;
    s->cfg = *c;
    sanitize(&s->cfg);
    const bool reset_needed = s->cfg.enabled &&
        (!previous.enabled || previous.split_hz != s->cfg.split_hz ||
         previous.threshold_dbfs != s->cfg.threshold_dbfs ||
         previous.release_ms != s->cfg.release_ms ||
         previous.hold_ms != s->cfg.hold_ms ||
         previous.rms_limit_enabled != s->cfg.rms_limit_enabled ||
         previous.rms_limit_dbfs != s->cfg.rms_limit_dbfs ||
         previous.rms_window_s != s->cfg.rms_window_s);

    /* Butterworth Q=1/sqrt2; two cascaded sections = Linkwitz-Riley 4 (LP and HP). */
    const float w0 = 2.0f * ABL_PI * s->cfg.split_hz / s->fs;
    const float cw = cosf(w0);
    const float al = sinf(w0) / (2.0f * 0.70710678f);
    const float a0 = 1.0f + al;
    s->lp.b0 = (1.0f - cw) * 0.5f / a0;
    s->lp.b1 = (1.0f - cw) / a0;
    s->lp.b2 = s->lp.b0;
    s->lp.a1 = -2.0f * cw / a0;
    s->lp.a2 = (1.0f - al) / a0;
    s->hp.b0 = (1.0f + cw) * 0.5f / a0;
    s->hp.b1 = -(1.0f + cw) / a0;
    s->hp.b2 = s->hp.b0;
    s->hp.a1 = s->lp.a1;
    s->hp.a2 = s->lp.a2;

    s->thr_lin = powf(10.0f, s->cfg.threshold_dbfs / 20.0f);
    s->rel_alpha = 1.0f - expf(-1.0f / (s->cfg.release_ms * 0.001f * s->fs));
    s->hold_samples = (uint32_t)(s->cfg.hold_ms * 0.001f * s->fs);
    s->rms_ms_alpha = 1.0f - expf(-1.0f / (s->cfg.rms_window_s * s->fs));
    s->rms_limit_lin = powf(10.0f, s->cfg.rms_limit_dbfs / 20.0f);

    if (reset_needed)
        abl_lite_reset(s);
}

void abl_lite_init(abl_lite_t *s, float sample_rate)
{
    if (!s)
        return;
    if (!isfinite(sample_rate) || sample_rate < 1000.0f)
        sample_rate = 44100.0f;
    memset(s, 0, sizeof *s);
    s->fs = sample_rate;
    uint32_t n = (uint32_t)(0.002f * sample_rate + 0.5f); /* 2 ms look-ahead */
    if (n < 8U) n = 8U;
    if (n >= ABL_LITE_MAX_LOOKAHEAD) n = ABL_LITE_MAX_LOOKAHEAD - 1U;
    s->N = n;
    abl_lite_config_t d;
    abl_lite_default_config(&d);
    apply_config(s, &d);
    abl_lite_reset(s);
    atomic_init(&s->cfg_seq, 0U);
    atomic_flag_clear(&s->cfg_writer_lock);
    atomic_init(&s->cfg_enabled_q, d.enabled ? 1U : 0U);
    atomic_init(&s->cfg_split_hz_q, f2q(d.split_hz));
    atomic_init(&s->cfg_threshold_dbfs_q, f2q(d.threshold_dbfs));
    atomic_init(&s->cfg_release_ms_q, f2q(d.release_ms));
    atomic_init(&s->cfg_hold_ms_q, f2q(d.hold_ms));
    atomic_init(&s->cfg_rms_limit_enabled_q, d.rms_limit_enabled ? 1U : 0U);
    atomic_init(&s->cfg_rms_limit_dbfs_q, f2q(d.rms_limit_dbfs));
    atomic_init(&s->cfg_rms_window_s_q, f2q(d.rms_window_s));
    atomic_init(&s->stat_bass_gr_q, f2q(0.0f));
    atomic_init(&s->stat_rms_gr_q, f2q(0.0f));
    s->applied_seq = 0U;
}

void abl_lite_set_config(abl_lite_t *s, const abl_lite_config_t *cfg)
{
    if (!s || !cfg)
        return;

    /* Serialize infrequent task-context writers; audio reads only atomic words. */
    while (atomic_flag_test_and_set_explicit(&s->cfg_writer_lock, memory_order_acquire)) {
    }
    const uint32_t q = atomic_load_explicit(&s->cfg_seq, memory_order_relaxed);
    const uint32_t odd = (q + 1U) | 1U;
    atomic_store_explicit(&s->cfg_seq, odd, memory_order_release);
    atomic_store_explicit(&s->cfg_enabled_q, cfg->enabled ? 1U : 0U, memory_order_relaxed);
    atomic_store_explicit(&s->cfg_split_hz_q, f2q(cfg->split_hz), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_threshold_dbfs_q, f2q(cfg->threshold_dbfs), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_release_ms_q, f2q(cfg->release_ms), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_hold_ms_q, f2q(cfg->hold_ms), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_rms_limit_enabled_q, cfg->rms_limit_enabled ? 1U : 0U, memory_order_relaxed);
    atomic_store_explicit(&s->cfg_rms_limit_dbfs_q, f2q(cfg->rms_limit_dbfs), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_rms_window_s_q, f2q(cfg->rms_window_s), memory_order_relaxed);
    atomic_store_explicit(&s->cfg_seq, odd + 1U, memory_order_release);
    atomic_flag_clear_explicit(&s->cfg_writer_lock, memory_order_release);
}

static void refresh_config(abl_lite_t *s)
{
    const uint32_t q1 = atomic_load_explicit(&s->cfg_seq, memory_order_acquire);
    if ((q1 & 1U) || q1 == s->applied_seq)
        return;

    abl_lite_config_t tmp;
    tmp.enabled = atomic_load_explicit(&s->cfg_enabled_q, memory_order_relaxed) != 0U;
    tmp.split_hz = q2f(atomic_load_explicit(&s->cfg_split_hz_q, memory_order_relaxed));
    tmp.threshold_dbfs = q2f(atomic_load_explicit(&s->cfg_threshold_dbfs_q, memory_order_relaxed));
    tmp.release_ms = q2f(atomic_load_explicit(&s->cfg_release_ms_q, memory_order_relaxed));
    tmp.hold_ms = q2f(atomic_load_explicit(&s->cfg_hold_ms_q, memory_order_relaxed));
    tmp.rms_limit_enabled = atomic_load_explicit(&s->cfg_rms_limit_enabled_q, memory_order_relaxed) != 0U;
    tmp.rms_limit_dbfs = q2f(atomic_load_explicit(&s->cfg_rms_limit_dbfs_q, memory_order_relaxed));
    tmp.rms_window_s = q2f(atomic_load_explicit(&s->cfg_rms_window_s_q, memory_order_relaxed));

    atomic_thread_fence(memory_order_acquire);
    const uint32_t q2 = atomic_load_explicit(&s->cfg_seq, memory_order_acquire);
    if (q1 != q2 || (q2 & 1U))
        return;

    apply_config(s, &tmp);
    s->applied_seq = q1;
}

/* Sliding-window minimum over the last N raw gains (monotonic deque). */
static inline float window_min(abl_lite_t *s, float v)
{
    const uint32_t mask = ABL_LITE_MAX_LOOKAHEAD - 1U;
    while (s->dq_count > 0U) {
        const uint32_t back = (s->dq_head + s->dq_count - 1U) & mask;
        if (s->dq_val[back] >= v)
            s->dq_count--;
        else
            break;
    }

    const uint32_t pos = (s->dq_head + s->dq_count) & mask;
    s->dq_idx[pos] = s->tick;
    s->dq_val[pos] = v;
    s->dq_count++;

    while (s->dq_count > 0U &&
           (uint32_t)(s->tick - s->dq_idx[s->dq_head]) >= s->N) {
        s->dq_head = (s->dq_head + 1U) & mask;
        s->dq_count--;
    }

    s->tick++;
    return s->dq_count ? s->dq_val[s->dq_head] : v;
}

void abl_lite_process(abl_lite_t *s, float *buf, size_t frames)
{
    if (!s || !buf || frames == 0U)
        return;
    refresh_config(s);
    if (!s->cfg.enabled || frames == 0U) {
        s->primed = false;
        return;
    }

    const uint32_t N = s->N;
    const float thr = s->thr_lin;
    float min_env = 1.0f;

    for (size_t f = 0; f < frames; ++f) {
        float x[2] = { buf[2U * f], buf[2U * f + 1U] };
        if (!isfinite(x[0])) x[0] = 0.0f;
        if (!isfinite(x[1])) x[1] = 0.0f;

        if (!s->primed) {
            /* Start with the delay line holding the current frame (no gap/click). */
            for (uint32_t i = 0; i < N; ++i) {
                s->dl_h[0][i] = x[0];
                s->dl_h[1][i] = x[1];
                s->dl_l[0][i] = 0.0f;
                s->dl_l[1][i] = 0.0f;
            }
            s->primed = true;
        }

        float low[2], high[2];
        for (unsigned c = 0; c < 2U; ++c) {
            low[c]  = bq(bq(x[c], &s->lp, &s->lp1[c]), &s->lp, &s->lp2[c]);
            high[c] = bq(bq(x[c], &s->hp, &s->hp1[c]), &s->hp, &s->hp2[c]);
        }

        const float peak = fmaxf(fabsf(low[0]), fabsf(low[1]));
        const float g_raw = (peak > thr) ? (thr / peak) : 1.0f;

        const uint32_t w = s->wpos;
        s->dl_h[0][w] = high[0]; s->dl_h[1][w] = high[1];
        s->dl_l[0][w] = low[0]; s->dl_l[1][w] = low[1];
        const uint32_t r = (w + 1U >= N) ? 0U : (w + 1U); /* written N-1 frames ago */
        s->wpos = r;

        /* The sliding minimum is the safe gain for the delayed sample.
         * Do not average: averaging can exceed the required gain. */
        const float g_min = window_min(s, g_raw);
        if (g_min < s->env) {
            s->env = g_min; /* look-ahead attack is anticipatory */
            s->hold = s->hold_samples;
        } else if (s->hold > 0U) {
            s->hold--;
        } else {
            s->env += s->rel_alpha * (g_min - s->env);
            if (s->env > g_min)
                s->env = g_min;
        }
        if (s->env < min_env) min_env = s->env;

        buf[2U * f]      = s->dl_h[0][r] + s->env * s->dl_l[0][r];
        buf[2U * f + 1U] = s->dl_h[1][r] + s->env * s->dl_l[1][r];

        if (s->cfg.rms_limit_enabled)
            s->ms += s->rms_ms_alpha * (0.5f * (x[0] * x[0] + x[1] * x[1]) - s->ms);
    }

    /* Sustained-RMS stage: one update per call, linear ramp across the block. */
    float rms_gr_db = 0.0f;
    if (s->cfg.rms_limit_enabled) {
        const float rms = sqrtf(s->ms);
        const float target = (rms > s->rms_limit_lin) ? (s->rms_limit_lin / rms) : 1.0f;
        const float tau = (target < s->g_rms) ? 0.3f : 3.0f;
        const float a = 1.0f - expf(-(float)frames / (tau * s->fs));
        const float g0 = s->g_rms;
        s->g_rms += a * (target - s->g_rms);
        const float step = (s->g_rms - g0) / (float)frames;
        float g = g0;
        for (size_t f = 0; f < frames; ++f) {
            g += step;
            buf[2U * f] *= g;
            buf[2U * f + 1U] *= g;
        }
        rms_gr_db = -20.0f * log10f(fmaxf(s->g_rms, 1.0e-6f));
    } else {
        s->g_rms = 1.0f;
    }

    /* Flush tiny values so silence cannot leave the FPU in slow denormal paths. */
    for (unsigned c = 0; c < 2U; ++c) {
        if (fabsf(s->lp1[c].z1) < 1e-20f) s->lp1[c].z1 = 0.0f;
        if (fabsf(s->lp1[c].z2) < 1e-20f) s->lp1[c].z2 = 0.0f;
        if (fabsf(s->lp2[c].z1) < 1e-20f) s->lp2[c].z1 = 0.0f;
        if (fabsf(s->lp2[c].z2) < 1e-20f) s->lp2[c].z2 = 0.0f;
        if (fabsf(s->hp1[c].z1) < 1e-20f) s->hp1[c].z1 = 0.0f;
        if (fabsf(s->hp1[c].z2) < 1e-20f) s->hp1[c].z2 = 0.0f;
        if (fabsf(s->hp2[c].z1) < 1e-20f) s->hp2[c].z1 = 0.0f;
        if (fabsf(s->hp2[c].z2) < 1e-20f) s->hp2[c].z2 = 0.0f;
    }

    const float bass_gr_db = -20.0f * log10f(fmaxf(min_env, 1.0e-6f));
    if (bass_gr_db > q2f(atomic_load_explicit(&s->stat_bass_gr_q, memory_order_relaxed)))
        atomic_store_explicit(&s->stat_bass_gr_q, f2q(bass_gr_db), memory_order_relaxed);
    if (rms_gr_db > q2f(atomic_load_explicit(&s->stat_rms_gr_q, memory_order_relaxed)))
        atomic_store_explicit(&s->stat_rms_gr_q, f2q(rms_gr_db), memory_order_relaxed);
}

void abl_lite_get_stats(abl_lite_t *s, float *bass_gr_db, float *rms_gr_db)
{
    if (!s) {
        if (bass_gr_db) *bass_gr_db = 0.0f;
        if (rms_gr_db) *rms_gr_db = 0.0f;
        return;
    }
    const uint32_t b = atomic_exchange_explicit(&s->stat_bass_gr_q, f2q(0.0f), memory_order_relaxed);
    const uint32_t r = atomic_exchange_explicit(&s->stat_rms_gr_q, f2q(0.0f), memory_order_relaxed);
    if (bass_gr_db) *bass_gr_db = q2f(b);
    if (rms_gr_db) *rms_gr_db = q2f(r);
}

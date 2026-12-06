```
diff --git a/components/abl_lite/CMakeLists.txt b/components/abl_lite/CMakeLists.txt
new file mode 100644
index 0000000..eed6276
--- /dev/null
+++ b/components/abl_lite/CMakeLists.txt
@@ -0,0 +1,4 @@
+idf_component_register(
+    SRCS "abl_lite.c"
+    INCLUDE_DIRS "."
+)
diff --git a/components/abl_lite/Kconfig b/components/abl_lite/Kconfig
new file mode 100644
index 0000000..9db0cd7
--- /dev/null
+++ b/components/abl_lite/Kconfig
@@ -0,0 +1,37 @@
+menu "ABL-lite bass limiter"
+
+config ABL_LITE_ENABLE
+    bool "Enable ABL-lite at boot"
+    default n
+    help
+        Look-ahead limiter on the bass band only, applied after AirPlay volume.
+        Adds about 2 ms of latency while enabled.
+
+config ABL_LITE_THRESHOLD_DBFS
+    int "Bass-band peak ceiling at the DAC (dBFS)"
+    range -40 0
+    default -12
+    help
+        Measure it by ear: play a 0 dBFS 50 Hz sine and raise the AirPlay
+        volume until the sub or amplifier distorts. The AirPlay volume maps to
+        30*(v-1) dB, so that setting in dB minus ~1.5 dB is a good start.
+
+config ABL_LITE_SPLIT_HZ
+    int "Bass band upper edge (Hz)"
+    range 80 300
+    default 150
+
+config ABL_LITE_RELEASE_MS
+    int "Release time (ms)"
+    range 50 2000
+    default 300
+
+config ABL_LITE_RMS_LIMIT_DBFS
+    int "Sustained full-band RMS limit (dBFS, 0 = off)"
+    range -40 0
+    default 0
+    help
+        Slow thermal-style limit for the whole signal (2 s average).
+        0 disables it.
+
+endmenu
diff --git a/components/abl_lite/abl_lite.c b/components/abl_lite/abl_lite.c
new file mode 100644
index 0000000..3f780eb
--- /dev/null
+++ b/components/abl_lite/abl_lite.c
@@ -0,0 +1,283 @@
+#include "abl_lite.h"
+
+#include <math.h>
+#include <string.h>
+
+#define ABL_PI 3.14159265358979f
+
+static inline float clampf(float x, float lo, float hi)
+{
+    return x < lo ? lo : (x > hi ? hi : x);
+}
+
+static inline uint32_t f2q(float v)
+{
+    uint32_t q;
+    memcpy(&q, &v, sizeof q);
+    return q;
+}
+
+static inline float q2f(uint32_t q)
+{
+    float v;
+    memcpy(&v, &q, sizeof v);
+    return v;
+}
+
+static inline float bq(float x, const abl_lite_bq_t *c, abl_lite_bqs_t *s)
+{
+    const float y = c->b0 * x + s->z1;
+    s->z1 = c->b1 * x - c->a1 * y + s->z2;
+    s->z2 = c->b2 * x - c->a2 * y;
+    return y;
+}
+
+static void sanitize(abl_lite_config_t *c)
+{
+    c->split_hz = clampf(c->split_hz, 80.0f, 300.0f);
+    c->threshold_dbfs = clampf(c->threshold_dbfs, -40.0f, 0.0f);
+    c->release_ms = clampf(c->release_ms, 50.0f, 2000.0f);
+    c->hold_ms = clampf(c->hold_ms, 0.0f, 100.0f);
+    c->rms_limit_dbfs = clampf(c->rms_limit_dbfs, -40.0f, 0.0f);
+    c->rms_window_s = clampf(c->rms_window_s, 0.5f, 10.0f);
+}
+
+void abl_lite_default_config(abl_lite_config_t *cfg)
+{
+    memset(cfg, 0, sizeof *cfg);
+    cfg->enabled = false;
+    cfg->split_hz = 150.0f;
+    cfg->threshold_dbfs = -12.0f;
+    cfg->release_ms = 300.0f;
+    cfg->hold_ms = 20.0f;
+    cfg->rms_limit_enabled = false;
+    cfg->rms_limit_dbfs = -20.0f;
+    cfg->rms_window_s = 2.0f;
+}
+
+void abl_lite_reset(abl_lite_t *s)
+{
+    s->primed = false;
+    memset(s->lp1, 0, sizeof s->lp1);
+    memset(s->lp2, 0, sizeof s->lp2);
+    memset(s->hp1, 0, sizeof s->hp1);
+    memset(s->hp2, 0, sizeof s->hp2);
+    memset(s->dl_h, 0, sizeof s->dl_h);
+    memset(s->dl_l, 0, sizeof s->dl_l);
+    s->wpos = 0;
+    s->dq_head = s->dq_count = s->tick = 0;
+    for (uint32_t i = 0; i < ABL_LITE_MAX_LOOKAHEAD; ++i)
+        s->avg_ring[i] = 1.0f;
+    s->avg_sum = (float)s->N;
+    s->avg_nonunity = 0;
+    s->env = 1.0f;
+    s->hold = 0;
+    s->ms = 0.0f;
+    s->g_rms = 1.0f;
+}
+
+static void apply_config(abl_lite_t *s, const abl_lite_config_t *c)
+{
+    const bool was_enabled = s->cfg.enabled;
+    s->cfg = *c;
+    sanitize(&s->cfg);
+
+    /* Butterworth Q=1/sqrt2; two cascaded sections = Linkwitz-Riley 4 (LP and HP). */
+    const float w0 = 2.0f * ABL_PI * s->cfg.split_hz / s->fs;
+    const float cw = cosf(w0);
+    const float al = sinf(w0) / (2.0f * 0.70710678f);
+    const float a0 = 1.0f + al;
+    s->lp.b0 = (1.0f - cw) * 0.5f / a0;
+    s->lp.b1 = (1.0f - cw) / a0;
+    s->lp.b2 = s->lp.b0;
+    s->lp.a1 = -2.0f * cw / a0;
+    s->lp.a2 = (1.0f - al) / a0;
+    s->hp.b0 = (1.0f + cw) * 0.5f / a0;
+    s->hp.b1 = -(1.0f + cw) / a0;
+    s->hp.b2 = s->hp.b0;
+    s->hp.a1 = s->lp.a1;
+    s->hp.a2 = s->lp.a2;
+
+    s->thr_lin = powf(10.0f, s->cfg.threshold_dbfs / 20.0f);
+    s->rel_alpha = 1.0f - expf(-1.0f / (s->cfg.release_ms * 0.001f * s->fs));
+    s->hold_samples = (uint32_t)(s->cfg.hold_ms * 0.001f * s->fs);
+    s->rms_ms_alpha = 1.0f - expf(-1.0f / (s->cfg.rms_window_s * s->fs));
+    s->rms_limit_lin = powf(10.0f, s->cfg.rms_limit_dbfs / 20.0f);
+
+    if (s->cfg.enabled && !was_enabled)
+        abl_lite_reset(s);
+}
+
+void abl_lite_init(abl_lite_t *s, float sample_rate)
+{
+    memset(s, 0, sizeof *s);
+    s->fs = sample_rate;
+    uint32_t n = (uint32_t)(0.002f * sample_rate + 0.5f); /* 2 ms look-ahead */
+    if (n < 8U) n = 8U;
+    if (n > ABL_LITE_MAX_LOOKAHEAD) n = ABL_LITE_MAX_LOOKAHEAD;
+    s->N = n;
+    abl_lite_config_t d;
+    abl_lite_default_config(&d);
+    apply_config(s, &d);
+    abl_lite_reset(s);
+    atomic_store(&s->cfg_seq, 0U);
+    s->applied_seq = 0U;
+    s->cfg_pending = d;
+}
+
+void abl_lite_set_config(abl_lite_t *s, const abl_lite_config_t *cfg)
+{
+    uint32_t q = atomic_load_explicit(&s->cfg_seq, memory_order_relaxed);
+    atomic_store_explicit(&s->cfg_seq, (q + 1U) | 1U, memory_order_release); /* odd = writing */
+    s->cfg_pending = *cfg;
+    atomic_store_explicit(&s->cfg_seq, ((q + 1U) | 1U) + 1U, memory_order_release);
+}
+
+static void refresh_config(abl_lite_t *s)
+{
+    const uint32_t q1 = atomic_load_explicit(&s->cfg_seq, memory_order_acquire);
+    if ((q1 & 1U) || q1 == s->applied_seq)
+        return;
+    abl_lite_config_t tmp = s->cfg_pending;
+    atomic_thread_fence(memory_order_acquire);
+    const uint32_t q2 = atomic_load_explicit(&s->cfg_seq, memory_order_relaxed);
+    if (q1 != q2)
+        return; /* torn read: try again next block */
+    apply_config(s, &tmp);
+    s->applied_seq = q1;
+}
+
+/* Sliding-window minimum over the last N raw gains (monotonic deque). */
+static inline float window_min(abl_lite_t *s, float v)
+{
+    const uint32_t mask = ABL_LITE_MAX_LOOKAHEAD - 1U;
+    while (s->dq_count > 0U) {
+        const uint32_t back = (s->dq_head + s->dq_count - 1U) & mask;
+        if (s->dq_val[back] >= v) s->dq_count--; else break;
+    }
+    const uint32_t pos = (s->dq_head + s->dq_count) & mask;
+    s->dq_idx[pos] = s->tick;
+    s->dq_val[pos] = v;
+    s->dq_count++;
+    while ((uint32_t)(s->tick - s->dq_idx[s->dq_head]) >= s->N) {
+        s->dq_head = (s->dq_head + 1U) & mask;
+        s->dq_count--;
+    }
+    s->tick++;
+    return s->dq_val[s->dq_head];
+}
+
+void abl_lite_process(abl_lite_t *s, float *buf, size_t frames)
+{
+    refresh_config(s);
+    if (!s->cfg.enabled || frames == 0U) {
+        s->primed = false;
+        return;
+    }
+
+    const uint32_t N = s->N;
+    const float thr = s->thr_lin;
+    float min_env = 1.0f;
+
+    for (size_t f = 0; f < frames; ++f) {
+        float x[2] = { buf[2U * f], buf[2U * f + 1U] };
+        if (!isfinite(x[0])) x[0] = 0.0f;
+        if (!isfinite(x[1])) x[1] = 0.0f;
+
+        if (!s->primed) {
+            /* Start with the delay line holding the current frame (no gap/click). */
+            for (uint32_t i = 0; i < N; ++i) {
+                s->dl_h[0][i] = x[0];
+                s->dl_h[1][i] = x[1];
+                s->dl_l[0][i] = 0.0f;
+                s->dl_l[1][i] = 0.0f;
+            }
+            s->primed = true;
+        }
+
+        float low[2], high[2];
+        for (unsigned c = 0; c < 2U; ++c) {
+            low[c]  = bq(bq(x[c], &s->lp, &s->lp1[c]), &s->lp, &s->lp2[c]);
+            high[c] = bq(bq(x[c], &s->hp, &s->hp1[c]), &s->hp, &s->hp2[c]);
+        }
+
+        const float peak = fmaxf(fabsf(low[0]), fabsf(low[1]));
+        const float g_raw = (peak > thr) ? (thr / peak) : 1.0f;
+
+        const uint32_t w = s->wpos;
+        s->dl_h[0][w] = high[0]; s->dl_h[1][w] = high[1];
+        s->dl_l[0][w] = low[0]; s->dl_l[1][w] = low[1];
+        const uint32_t r = (w + 1U >= N) ? 0U : (w + 1U); /* written N-1 frames ago */
+        s->wpos = r;
+
+        /* min over N, then box average over N, with delay N-1: guarantees
+         * g <= g_raw for the sample being output (no overshoot). */
+        const float g_min = window_min(s, g_raw);
+        const uint32_t ai = s->tick % N;
+        const float old = s->avg_ring[ai];
+        s->avg_ring[ai] = g_min;
+        if (old != 1.0f) s->avg_nonunity--;
+        if (g_min != 1.0f) s->avg_nonunity++;
+        s->avg_sum = (s->avg_nonunity == 0U) ? (float)N : (s->avg_sum + g_min - old);
+        const float gs = fminf(s->avg_sum / (float)N, 1.0f);
+
+        if (gs <= s->env) { s->env = gs; s->hold = s->hold_samples; }
+        else if (s->hold > 0U) { s->hold--; }
+        else { s->env += s->rel_alpha * (gs - s->env); }
+        if (s->env > 1.0f) s->env = 1.0f;
+        if (s->env < min_env) min_env = s->env;
+
+        buf[2U * f]      = s->dl_h[0][r] + s->env * s->dl_l[0][r];
+        buf[2U * f + 1U] = s->dl_h[1][r] + s->env * s->dl_l[1][r];
+
+        if (s->cfg.rms_limit_enabled)
+            s->ms += s->rms_ms_alpha * (0.5f * (x[0] * x[0] + x[1] * x[1]) - s->ms);
+    }
+
+    /* Sustained-RMS stage: one update per call, linear ramp across the block. */
+    float rms_gr_db = 0.0f;
+    if (s->cfg.rms_limit_enabled) {
+        const float rms = sqrtf(s->ms);
+        const float target = (rms > s->rms_limit_lin) ? (s->rms_limit_lin / rms) : 1.0f;
+        const float tau = (target < s->g_rms) ? 0.3f : 3.0f;
+        const float a = 1.0f - expf(-(float)frames / (tau * s->fs));
+        const float g0 = s->g_rms;
+        s->g_rms += a * (target - s->g_rms);
+        const float step = (s->g_rms - g0) / (float)frames;
+        float g = g0;
+        for (size_t f = 0; f < frames; ++f) {
+            g += step;
+            buf[2U * f] *= g;
+            buf[2U * f + 1U] *= g;
+        }
+        rms_gr_db = -20.0f * log10f(fmaxf(s->g_rms, 1.0e-6f));
+    } else {
+        s->g_rms = 1.0f;
+    }
+
+    /* Flush tiny values so silence cannot leave the FPU in slow denormal paths. */
+    for (unsigned c = 0; c < 2U; ++c) {
+        if (fabsf(s->lp1[c].z1) < 1e-20f) s->lp1[c].z1 = 0.0f;
+        if (fabsf(s->lp1[c].z2) < 1e-20f) s->lp1[c].z2 = 0.0f;
+        if (fabsf(s->lp2[c].z1) < 1e-20f) s->lp2[c].z1 = 0.0f;
+        if (fabsf(s->lp2[c].z2) < 1e-20f) s->lp2[c].z2 = 0.0f;
+        if (fabsf(s->hp1[c].z1) < 1e-20f) s->hp1[c].z1 = 0.0f;
+        if (fabsf(s->hp1[c].z2) < 1e-20f) s->hp1[c].z2 = 0.0f;
+        if (fabsf(s->hp2[c].z1) < 1e-20f) s->hp2[c].z1 = 0.0f;
+        if (fabsf(s->hp2[c].z2) < 1e-20f) s->hp2[c].z2 = 0.0f;
+    }
+
+    const float bass_gr_db = -20.0f * log10f(fmaxf(min_env, 1.0e-6f));
+    if (bass_gr_db > q2f(atomic_load_explicit(&s->stat_bass_gr_q, memory_order_relaxed)))
+        atomic_store_explicit(&s->stat_bass_gr_q, f2q(bass_gr_db), memory_order_relaxed);
+    if (rms_gr_db > q2f(atomic_load_explicit(&s->stat_rms_gr_q, memory_order_relaxed)))
+        atomic_store_explicit(&s->stat_rms_gr_q, f2q(rms_gr_db), memory_order_relaxed);
+}
+
+void abl_lite_get_stats(abl_lite_t *s, float *bass_gr_db, float *rms_gr_db)
+{
+    const uint32_t b = atomic_exchange_explicit(&s->stat_bass_gr_q, f2q(0.0f), memory_order_relaxed);
+    const uint32_t r = atomic_exchange_explicit(&s->stat_rms_gr_q, f2q(0.0f), memory_order_relaxed);
+    if (bass_gr_db) *bass_gr_db = q2f(b);
+    if (rms_gr_db) *rms_gr_db = q2f(r);
+}
diff --git a/components/abl_lite/abl_lite.h b/components/abl_lite/abl_lite.h
new file mode 100644
index 0000000..3c7bee3
--- /dev/null
+++ b/components/abl_lite/abl_lite.h
@@ -0,0 +1,105 @@
+#pragma once
+/*
+ * ABL-lite: bass-band look-ahead limiter + optional sustained-RMS limiter.
+ *
+ * Runs on the FINAL output signal (after AirPlay volume, before the output
+ * soft limiter / DAC quantisation), so thresholds are real dBFS at the DAC.
+ * It is a simplified, measurement-free relative of the idea B&O describe for
+ * ABL: when the signal demands too much from the bass path, pull back only
+ * the bass band. It does NOT model driver excursion or voice-coil heating.
+ *
+ *   low  = LR4 lowpass(x)                (split_hz)
+ *   high = LR4 highpass(x)               (LR4 low + high = flat-magnitude allpass)
+ *   y    = high + g * low                (g <= 1, only the bass band is scaled)
+ *
+ * The ceiling is exact for the LR4 low band. Energy near split_hz also passes
+ * through the high branch (LR4 HP is only about -11 dB at 0.73*split_hz), so a
+ * broadband bass-heavy signal can measure up to ~2-3 dB above the ceiling.
+ *
+ * Note: with g = 1 the output is the input passed through the LR4 allpass
+ * (flat magnitude, phase rotation around/below split_hz), delayed by the
+ * look-ahead. A subtractive split (x - low) was rejected: it keeps most of
+ * the bass in the "high" band because of the lowpass phase shift.
+ *
+ * g comes from a stereo-linked peak detector on `low`, a sliding-window
+ * minimum + box average over the look-ahead window (no overshoot), then a
+ * hold + one-pole release. Latency = lookahead - 1 frames (~2 ms at 44.1 kHz)
+ * only while enabled.
+ */
+#include <stdatomic.h>
+#include <stdbool.h>
+#include <stddef.h>
+#include <stdint.h>
+
+#ifdef __cplusplus
+extern "C" {
+#endif
+
+#define ABL_LITE_MAX_LOOKAHEAD 128U /* power of two */
+
+typedef struct {
+    bool  enabled;
+    float split_hz;         /* 80..300   bass band upper edge                     */
+    float threshold_dbfs;   /* -40..0    max bass-band peak at the DAC output     */
+    float release_ms;       /* 50..2000  gain recovery time constant              */
+    float hold_ms;          /* 0..100    keep gain down this long after a peak    */
+    bool  rms_limit_enabled;
+    float rms_limit_dbfs;   /* -40..0    max sustained full-band RMS (thermal)    */
+    float rms_window_s;     /* 0.5..10   RMS averaging time constant              */
+} abl_lite_config_t;
+
+typedef struct { float b0, b1, b2, a1, a2; } abl_lite_bq_t;
+typedef struct { float z1, z2; } abl_lite_bqs_t;
+
+typedef struct abl_lite {
+    float fs;
+
+    /* Control -> audio hand-off (single writer, seqlock). */
+    _Atomic uint32_t cfg_seq;
+    abl_lite_config_t cfg_pending;
+    uint32_t applied_seq;
+    abl_lite_config_t cfg;
+
+    /* Derived (audio task only). */
+    abl_lite_bq_t lp, hp;
+    float thr_lin, rel_alpha, rms_ms_alpha, rms_limit_lin;
+    uint32_t hold_samples, N;
+
+    /* State (audio task only). */
+    bool primed;
+    abl_lite_bqs_t lp1[2], lp2[2], hp1[2], hp2[2];
+    float dl_h[2][ABL_LITE_MAX_LOOKAHEAD];
+    float dl_l[2][ABL_LITE_MAX_LOOKAHEAD];
+    uint32_t wpos;
+    uint32_t dq_idx[ABL_LITE_MAX_LOOKAHEAD];
+    float    dq_val[ABL_LITE_MAX_LOOKAHEAD];
+    uint32_t dq_head, dq_count, tick;
+    float avg_ring[ABL_LITE_MAX_LOOKAHEAD];
+    float avg_sum;
+    uint32_t avg_nonunity;
+    float env;
+    uint32_t hold;
+    float ms, g_rms;
+
+    /* Diagnostics: max gain reduction (dB, >= 0) since last read. */
+    _Atomic uint32_t stat_bass_gr_q;
+    _Atomic uint32_t stat_rms_gr_q;
+} abl_lite_t;
+
+void abl_lite_default_config(abl_lite_config_t *cfg);
+void abl_lite_init(abl_lite_t *s, float sample_rate);
+void abl_lite_reset(abl_lite_t *s);
+
+/* Any task. Values are clamped to the ranges above. */
+void abl_lite_set_config(abl_lite_t *s, const abl_lite_config_t *cfg);
+
+/* Audio task only. In-place, interleaved stereo float, normalised +-1.0.
+ * Disabled -> returns immediately and leaves the buffer untouched. */
+void abl_lite_process(abl_lite_t *s, float *interleaved, size_t frames);
+
+/* Any task. Returns max gain reduction (dB) since the previous call and resets it. */
+void abl_lite_get_stats(abl_lite_t *s, float *bass_gr_db, float *rms_gr_db);
+
+#ifdef __cplusplus
+}
+#endif
diff --git a/components/abl_lite/test_abl_lite.c b/components/abl_lite/test_abl_lite.c
new file mode 100644
index 0000000..d63771c
--- /dev/null
+++ b/components/abl_lite/test_abl_lite.c
@@ -0,0 +1,242 @@
+/* Host test: gcc -O2 -o test_abl test_abl_lite.c abl_lite.c -lm && ./test_abl */
+#include "abl_lite.h"
+#include <math.h>
+#include <stdio.h>
+#include <stdlib.h>
+#include <string.h>
+#include <time.h>
+
+#define FS 44100.0f
+static int g_fail = 0;
+#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
+static float db(float x) { return 20.0f * log10f(fmaxf(x, 1e-12f)); }
+
+static double goertzel_amp(const float *x, size_t n, double f)
+{
+    const double w = 2.0 * M_PI * f / FS, c = 2.0 * cos(w);
+    double s1 = 0, s2 = 0;
+    for (size_t i = 0; i < n; ++i) { double s = x[i] + c * s1 - s2; s2 = s1; s1 = s; }
+    const double re = s1 - s2 * cos(w), im = s2 * sin(w);
+    return 2.0 * sqrt(re * re + im * im) / (double)n;
+}
+
+static void lr4_lp(const float *x, float *y, size_t n, float fc)
+{
+    const float w0 = 2.0f * (float)M_PI * fc / FS, cw = cosf(w0), al = sinf(w0) / (2.0f * 0.70710678f), a0 = 1 + al;
+    const float b0 = (1 - cw) * 0.5f / a0, b1 = (1 - cw) / a0, a1 = -2 * cw / a0, a2 = (1 - al) / a0;
+    float z[2][2] = {{0}};
+    for (size_t i = 0; i < n; ++i) {
+        float v = x[i];
+        for (int k = 0; k < 2; ++k) {
+            float o = b0 * v + z[k][0];
+            z[k][0] = b1 * v - a1 * o + z[k][1];
+            z[k][1] = b0 * v - a2 * o;
+            v = o;
+        }
+        y[i] = v;
+    }
+}
+
+static abl_lite_t S;
+static void setup(float thr_db, float rel_ms)
+{
+    abl_lite_init(&S, FS);
+    abl_lite_config_t c; abl_lite_default_config(&c);
+    c.enabled = true; c.threshold_dbfs = thr_db; c.release_ms = rel_ms;
+    abl_lite_set_config(&S, &c);
+}
+
+static void run_blocks(float *buf, size_t frames, size_t blk)
+{
+    for (size_t o = 0; o < frames; o += blk) {
+        size_t n = (frames - o < blk) ? frames - o : blk;
+        abl_lite_process(&S, buf + 2 * o, n);
+    }
+}
+
+int main(void)
+{
+    const size_t NF = (size_t)(FS * 3);
+    float *in = malloc(NF * 2 * sizeof(float)), *out = malloc(NF * 2 * sizeof(float));
+    float *m = malloc(NF * sizeof(float)), *tmp = malloc(NF * sizeof(float));
+
+    printf("T1 disabled = bit-exact passthrough\n");
+    for (size_t i = 0; i < NF; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2 * M_PI * 50 * i / FS);
+    memcpy(out, in, NF * 2 * sizeof(float));
+    abl_lite_init(&S, FS);
+    run_blocks(out, NF, 352);
+    CHECK(memcmp(in, out, NF * 2 * sizeof(float)) == 0, "disabled path altered the signal");
+
+    printf("T2 below threshold: flat magnitude (LR4 allpass), delayed N-1 frames\n");
+    {
+        setup(-12, 300);
+        const float fl[] = {30, 50, 100, 150, 300, 1000, 8000};
+        double worst = 0;
+        for (size_t k = 0; k < sizeof fl / sizeof fl[0]; ++k) {
+            setup(-12, 300);
+            const size_t n = (size_t)(FS * 1.0);
+            for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.1f * sinf(2 * M_PI * fl[k] * i / FS);
+            memcpy(out, in, n * 2 * sizeof(float));
+            run_blocks(out, n, 352);
+            const size_t s0 = (size_t)(FS * 0.5), len = (size_t)(FS * 0.4);
+            for (size_t i = 0; i < len; ++i) m[i] = out[2 * (s0 + i)];
+            const double a = goertzel_amp(m, len, fl[k]);
+            worst = fmax(worst, fabs(db(a / 0.1)));
+        }
+        printf("  worst magnitude deviation 30 Hz..8 kHz: %.4f dB; latency %u frames (%.2f ms)\n", worst, S.N - 1, 1000.0 * (S.N - 1) / FS);
+        CHECK(worst < 0.05, "below-threshold magnitude not flat (%.4f dB)", worst);
+    }
+
+    printf("T3 hard guarantee: applied gain * delayed bass-band peak <= threshold, every sample\n");
+    {
+        srand(7);
+        const float thr_db = -12.0f, thr = powf(10, thr_db / 20);
+        setup(thr_db, 300);
+        for (size_t i = 0; i < NF; ++i) {
+            const float t = i / FS;
+            float env = (fmodf(t, 0.5f) < 0.12f) ? 1.0f : 0.25f;  /* kick-like bursts */
+            float v = env * (0.7f * sinf(2*M_PI*45*t) + 0.5f * sinf(2*M_PI*70*t) + 0.3f * sinf(2*M_PI*110*t))
+                      + 0.1f * ((float)rand() / RAND_MAX - 0.5f);
+            in[2*i] = v; in[2*i+1] = 0.8f * v;
+        }
+        /* Independent LR4 lowpass of the input = detector signal. Applied gain = S.env after each frame. */
+        float *inL = malloc(NF * sizeof(float)), *inR = malloc(NF * sizeof(float)), *lowL = malloc(NF * sizeof(float)), *lowR = malloc(NF * sizeof(float));
+        for (size_t i = 0; i < NF; ++i) { inL[i] = in[2*i]; inR[i] = in[2*i+1]; }
+        lr4_lp(inL, lowL, NF, 150); lr4_lp(inR, lowR, NF, 150);
+        memcpy(out, in, NF * 2 * sizeof(float));
+        const size_t Dd = S.N - 1;
+        float worst = 0, in_peak = 0, maxgr = 0;
+        for (size_t i = 0; i < NF; ++i) {
+            abl_lite_process(&S, out + 2 * i, 1);
+            if (i >= Dd + 4000) {
+                const size_t j = i - Dd;
+                worst = fmaxf(worst, S.env * fmaxf(fabsf(lowL[j]), fabsf(lowR[j])));
+                in_peak = fmaxf(in_peak, fmaxf(fabsf(lowL[j]), fabsf(lowR[j])));
+                maxgr = fmaxf(maxgr, -db(S.env));
+            }
+        }
+        printf("  input bass peak %.2f dBFS -> limited bass component %.4f dBFS (threshold %.1f); max gain reduction %.1f dB\n", db(in_peak), db(worst), thr_db, maxgr);
+        CHECK(worst <= thr * 1.0005f, "bass component %.5f exceeds threshold %.5f", worst, thr);
+        /* Real-world check: measure bass actually present in the output with an independent filter. */
+        float *oL = malloc(NF * sizeof(float)), *oLl = malloc(NF * sizeof(float));
+        for (size_t i = 0; i < NF; ++i) oL[i] = out[2*i];
+        lr4_lp(oL, oLl, NF, 150);
+        float op = 0; for (size_t i = 4000; i < NF; ++i) op = fmaxf(op, fabsf(oLl[i]));
+        printf("  independent bass-band measurement of the actual output: peak %.2f dBFS (threshold %.1f)\n", db(op), thr_db);
+        /* Energy near split_hz leaks through the HP branch (LR4 HP is only -11 dB at 0.73*fc), so the real bass peak can sit a few dB above the ceiling. */
+        CHECK(op <= thr * 1.41f, "actual output bass peak %.2f dBFS more than 3 dB above threshold", db(op));
+        free(inL); free(inR); free(lowL); free(lowR); free(oL); free(oLl);
+    }
+
+    printf("T4 steady 50 Hz sine at 0.9: level, ripple, harmonic distortion\n");
+    {
+        setup(-12, 300);
+        const size_t n = NF;
+        for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2 * M_PI * 50 * i / FS);
+        memcpy(out, in, n * 2 * sizeof(float));
+        run_blocks(out, n, 352);
+        const size_t start = (size_t)(FS * 1.0), len = (size_t)(FS * 1.0); /* 50 whole cycles */
+        for (size_t i = 0; i < len; ++i) m[i] = out[2 * (start + i)];
+        const double f1 = goertzel_amp(m, len, 50);
+        double h = 0; for (int k = 2; k <= 8; ++k) { double a = goertzel_amp(m, len, 50.0 * k); h += a * a; }
+        float lo, hi; lo = 9, hi = -9; for (size_t i = 0; i < len; ++i) { lo = fminf(lo, m[i]); hi = fmaxf(hi, m[i]); }
+        lr4_lp(m, tmp, len, 150);
+        printf("  fundamental %.2f dBFS (in %.2f), THD(2..8) %.1f dB, out peak %.2f dBFS\n", db(f1), db(0.9f), db(sqrt(h) / f1), db(fmaxf(hi, -lo)));
+        CHECK(f1 > 0.22 && f1 < 0.28, "steady level %.3f not near the -12 dBFS ceiling", f1);
+    }
+
+    printf("T5 highs untouched while bass is limited (50 Hz @0.9 + 2 kHz @0.1)\n");
+    {
+        setup(-12, 300);
+        const size_t n = NF;
+        for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2*M_PI*50*i/FS) + 0.1f * sinf(2*M_PI*2000*i/FS);
+        memcpy(out, in, n * 2 * sizeof(float));
+        run_blocks(out, n, 352);
+        const size_t start = (size_t)(FS * 1.0), len = (size_t)(FS * 1.0);
+        for (size_t i = 0; i < len; ++i) m[i] = out[2 * (start + i)];
+        const double a = goertzel_amp(m, len, 2000);
+        printf("  2 kHz: in %.3f out %.3f  (%.3f dB)\n", 0.1, a, db(a / 0.1));
+        CHECK(fabs(db(a / 0.1)) < 0.2, "high band changed by %.3f dB", db(a / 0.1));
+    }
+
+    printf("T6 attack/recovery after a burst\n");
+    {
+        setup(-12, 300);
+        size_t rec = 0; int in_burst = 1; size_t burst_end = (size_t)(FS * 1.0);
+        float minenv = 1;
+        for (size_t i = 0; i < (size_t)(FS * 4); ++i) {
+            const float a = (i < burst_end) ? 0.9f : 0.08f;
+            float fr[2] = { a * sinf(2*M_PI*50*i/FS), a * sinf(2*M_PI*50*i/FS) };
+            abl_lite_process(&S, fr, 1);
+            if (i < burst_end) minenv = fminf(minenv, S.env);
+            else if (!rec && S.env > 0.944f) rec = i - burst_end;
+            (void)in_burst;
+        }
+        printf("  max gain reduction %.2f dB; gain back within 0.5 dB after %.0f ms (release 300 ms, hold 20 ms)\n", -db(minenv), 1000.0 * rec / FS);
+        CHECK(rec > 0, "never recovered");
+    }
+
+    printf("T7 sustained RMS limiter: noise at -10 dBFS RMS, limit -20 dBFS\n");
+    {
+        abl_lite_init(&S, FS);
+        abl_lite_config_t c; abl_lite_default_config(&c);
+        c.enabled = true; c.threshold_dbfs = 0; c.rms_limit_enabled = true; c.rms_limit_dbfs = -20; c.rms_window_s = 2;
+        abl_lite_set_config(&S, &c);
+        srand(3);
+        const size_t n = (size_t)(FS * 20); double acc = 0; size_t cnt = 0;
+        float blk[352 * 2];
+        for (size_t o = 0; o < n; o += 352) {
+            for (int i = 0; i < 352 * 2; ++i) { float u = 0; for (int k = 0; k < 6; ++k) u += (float)rand() / RAND_MAX - 0.5f; blk[i] = u * 0.316f * 0.7071f * 1.0f; }
+            abl_lite_process(&S, blk, 352);
+            if (o > (size_t)(FS * 14)) for (int i = 0; i < 352 * 2; ++i) { acc += blk[i] * blk[i]; cnt++; }
+        }
+        float b, r; abl_lite_get_stats(&S, &b, &r);
+        printf("  settled output RMS %.1f dBFS, max RMS gain reduction %.1f dB\n", 10 * log10(acc / cnt), r);
+        CHECK(fabs(10 * log10(acc / cnt) + 20.0) < 2.0, "RMS limiter did not settle near -20 dBFS");
+    }
+
+    printf("T8 stress: random block sizes, NaN/Inf inputs, full-scale noise\n");
+    {
+        setup(-12, 300);
+        srand(11); int bad = 0;
+        float blk[512 * 2];
+        for (int it = 0; it < 4000; ++it) {
+            size_t nfr = 1 + rand() % 512;
+            for (size_t i = 0; i < nfr * 2; ++i) blk[i] = 2.0f * ((float)rand() / RAND_MAX - 0.5f) * 2.0f;
+            if (it % 500 == 0) blk[0] = NAN;
+            if (it % 777 == 0) blk[1] = INFINITY;
+            abl_lite_process(&S, blk, nfr);
+            for (size_t i = 0; i < nfr * 2; ++i) if (!isfinite(blk[i])) bad++;
+        }
+        CHECK(bad == 0, "%d non-finite outputs", bad);
+    }
+
+    printf("T9 config change while running (enable -> disable -> enable)\n");
+    {
+        setup(-12, 300);
+        abl_lite_config_t c; abl_lite_default_config(&c); c.enabled = true;
+        float blk[352 * 2]; int bad = 0;
+        for (int it = 0; it < 300; ++it) {
+            for (int i = 0; i < 352; ++i) blk[2*i] = blk[2*i+1] = 0.5f * sinf(2*M_PI*60*(it*352+i)/FS);
+            if (it == 100) { c.enabled = false; abl_lite_set_config(&S, &c); }
+            if (it == 200) { c.enabled = true; c.threshold_dbfs = -20; abl_lite_set_config(&S, &c); }
+            abl_lite_process(&S, blk, 352);
+            for (int i = 0; i < 704; ++i) if (!isfinite(blk[i]) || fabsf(blk[i]) > 1.0f) bad++;
+        }
+        CHECK(bad == 0, "bad samples after reconfiguration");
+    }
+
+    {
+        setup(-12, 300);
+        for (size_t i = 0; i < NF; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2*M_PI*50*i/FS) + 0.1f * sinf(2*M_PI*2000*i/FS);
+        memcpy(out, in, NF * 2 * sizeof(float));
+        struct timespec t0, t1; clock_gettime(CLOCK_MONOTONIC, &t0);
+        run_blocks(out, NF, 352);
+        clock_gettime(CLOCK_MONOTONIC, &t1);
+        double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)NF;
+        printf("\nInfo: host speed %.0f ns/frame (x86, NOT representative of ESP32-S3)\n", ns);
+    }
+
+    printf("\n%s (%d failures)\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED", g_fail);
+    return g_fail ? 1 : 0;
+}
diff --git a/components/i2s_output/CMakeLists.txt b/components/i2s_output/CMakeLists.txt
index 54ca5a6..ea370a0 100644
--- a/components/i2s_output/CMakeLists.txt
+++ b/components/i2s_output/CMakeLists.txt
@@ -1,5 +1,5 @@
 idf_component_register(
     SRCS "i2s_output.c"
     INCLUDE_DIRS "."
-    REQUIRES driver
+    REQUIRES driver abl_lite
 )
\ No newline at end of file
diff --git a/components/i2s_output/i2s_output.c b/components/i2s_output/i2s_output.c
index 8be956b..992f738 100644
--- a/components/i2s_output/i2s_output.c
+++ b/components/i2s_output/i2s_output.c
@@ -9,6 +9,8 @@
 #include "esp_log.h"
 #include "freertos/FreeRTOS.h"
 #include "freertos/task.h"
+#include "sdkconfig.h"
+#include "abl_lite.h"
 
 static const char *TAG = "i2s_output";
 
@@ -62,6 +64,22 @@ static float current_transition_gain = 1.0f;      /* Owned by the I2S output tas
 static int32_t volume_buffer[I2S_VOLUME_BUFFER_SAMPLES];
 static uint32_t dither_rng = 0x6D2B79F5U;
 
+/* Bass-band protection on the real output level (after AirPlay volume). */
+#ifndef CONFIG_ABL_LITE_THRESHOLD_DBFS
+#define CONFIG_ABL_LITE_THRESHOLD_DBFS (-12)
+#endif
+#ifndef CONFIG_ABL_LITE_SPLIT_HZ
+#define CONFIG_ABL_LITE_SPLIT_HZ 150
+#endif
+#ifndef CONFIG_ABL_LITE_RELEASE_MS
+#define CONFIG_ABL_LITE_RELEASE_MS 300
+#endif
+#ifndef CONFIG_ABL_LITE_RMS_LIMIT_DBFS
+#define CONFIG_ABL_LITE_RMS_LIMIT_DBFS 0
+#endif
+static abl_lite_t s_abl;
+static float abl_buffer[I2S_VOLUME_BUFFER_SAMPLES];
+
 static i2s_chan_handle_t tx_handle = NULL;
 
 static inline float dither_uniform(void)
@@ -160,6 +178,21 @@ void i2s_output_init(int bck_pin, int ws_pin, int dout_pin)
     atomic_store_explicit(&target_transition_q, 1000000U, memory_order_relaxed);
     atomic_store_explicit(&transition_restart_requested, false, memory_order_relaxed);
 
+    abl_lite_init(&s_abl, 44100.0f);
+    {
+        abl_lite_config_t abl_cfg;
+        abl_lite_default_config(&abl_cfg);
+#ifdef CONFIG_ABL_LITE_ENABLE
+        abl_cfg.enabled = true;
+#endif
+        abl_cfg.threshold_dbfs = (float)CONFIG_ABL_LITE_THRESHOLD_DBFS;
+        abl_cfg.split_hz = (float)CONFIG_ABL_LITE_SPLIT_HZ;
+        abl_cfg.release_ms = (float)CONFIG_ABL_LITE_RELEASE_MS;
+        abl_cfg.rms_limit_enabled = (CONFIG_ABL_LITE_RMS_LIMIT_DBFS < 0);
+        abl_cfg.rms_limit_dbfs = (float)CONFIG_ABL_LITE_RMS_LIMIT_DBFS;
+        abl_lite_set_config(&s_abl, &abl_cfg);
+    }
+
     ESP_LOGI(TAG, "Initializing I2S with pins - BCK: %d, WS: %d, DOUT: %d",
              bck_pin, ws_pin, dout_pin);
 
@@ -261,8 +294,16 @@ void i2s_output_write_f32(const float *samples, size_t frame_count)
 
             const float output_gain = current_volume * current_transition_gain;
             const size_t sample = (frame_offset + frame) * 2U;
-            float left = samples[sample] * output_gain;
-            float right = samples[sample + 1U] * output_gain;
+            abl_buffer[frame * 2U] = samples[sample] * output_gain;
+            abl_buffer[frame * 2U + 1U] = samples[sample + 1U] * output_gain;
+        }
+
+        /* Bass-band limiter at the real DAC level; returns immediately when disabled. */
+        abl_lite_process(&s_abl, abl_buffer, chunk_frames);
+
+        for (size_t frame = 0; frame < chunk_frames; ++frame) {
+            float left = abl_buffer[frame * 2U];
+            float right = abl_buffer[frame * 2U + 1U];
 
             /* One stereo-linked soft-knee stage after all float processing. */
             apply_stereo_soft_limiter(&left, &right);
@@ -328,6 +369,17 @@ void i2s_output_write(const uint8_t *data, size_t len)
     }
 }
 
+void i2s_output_abl_configure(const abl_lite_config_t *cfg)
+{
+    if (cfg)
+        abl_lite_set_config(&s_abl, cfg);
+}
+
+void i2s_output_abl_get_stats(float *bass_gr_db, float *rms_gr_db)
+{
+    abl_lite_get_stats(&s_abl, bass_gr_db, rms_gr_db);
+}
+
 void i2s_output_deinit(void)
 {
     if (tx_handle) {
diff --git a/components/i2s_output/i2s_output.h b/components/i2s_output/i2s_output.h
index 16b98a6..2fe879a 100644
--- a/components/i2s_output/i2s_output.h
+++ b/components/i2s_output/i2s_output.h
@@ -5,6 +5,8 @@
 #include <stddef.h>
 #include <stdbool.h>
 
+#include "abl_lite.h"
+
 /**
  * @brief Initialize I2S output with the given pin assignments.
  *        Pin values should come from config_manager_load().
@@ -38,4 +40,8 @@ void i2s_output_transition_begin(void);
 void i2s_output_transition_end(void);
 void i2s_output_request_fade_in(void);
 
+/* ABL-lite bass limiter (applied after volume, before the final soft limiter). */
+void i2s_output_abl_configure(const abl_lite_config_t *cfg);
+void i2s_output_abl_get_stats(float *bass_gr_db, float *rms_gr_db); /* max dB reduction since last call */
+
 #endif // I2S_OUTPUT_H
\ No newline at end of file
```
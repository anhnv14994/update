/* Host test: gcc -O2 -o test_abl test_abl_lite.c abl_lite.c -lm && ./test_abl */
#include "abl_lite.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FS 44100.0f
static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static float db(float x) { return 20.0f * log10f(fmaxf(x, 1e-12f)); }

static double goertzel_amp(const float *x, size_t n, double f)
{
    const double w = 2.0 * M_PI * f / FS, c = 2.0 * cos(w);
    double s1 = 0, s2 = 0;
    for (size_t i = 0; i < n; ++i) { double s = x[i] + c * s1 - s2; s2 = s1; s1 = s; }
    const double re = s1 - s2 * cos(w), im = s2 * sin(w);
    return 2.0 * sqrt(re * re + im * im) / (double)n;
}

static void lr4_lp(const float *x, float *y, size_t n, float fc)
{
    const float w0 = 2.0f * (float)M_PI * fc / FS, cw = cosf(w0), al = sinf(w0) / (2.0f * 0.70710678f), a0 = 1 + al;
    const float b0 = (1 - cw) * 0.5f / a0, b1 = (1 - cw) / a0, a1 = -2 * cw / a0, a2 = (1 - al) / a0;
    float z[2][2] = {{0}};
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        for (int k = 0; k < 2; ++k) {
            float o = b0 * v + z[k][0];
            z[k][0] = b1 * v - a1 * o + z[k][1];
            z[k][1] = b0 * v - a2 * o;
            v = o;
        }
        y[i] = v;
    }
}

static abl_lite_t S;
static void setup(float thr_db, float rel_ms)
{
    abl_lite_init(&S, FS);
    abl_lite_config_t c; abl_lite_default_config(&c);
    c.enabled = true; c.threshold_dbfs = thr_db; c.release_ms = rel_ms;
    abl_lite_set_config(&S, &c);
}

static void run_blocks(float *buf, size_t frames, size_t blk)
{
    for (size_t o = 0; o < frames; o += blk) {
        size_t n = (frames - o < blk) ? frames - o : blk;
        abl_lite_process(&S, buf + 2 * o, n);
    }
}

int main(void)
{
    const size_t NF = (size_t)(FS * 3);
    float *in = malloc(NF * 2 * sizeof(float)), *out = malloc(NF * 2 * sizeof(float));
    float *m = malloc(NF * sizeof(float)), *tmp = malloc(NF * sizeof(float));

    printf("T1 disabled = bit-exact passthrough\n");
    for (size_t i = 0; i < NF; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2 * M_PI * 50 * i / FS);
    memcpy(out, in, NF * 2 * sizeof(float));
    abl_lite_init(&S, FS);
    run_blocks(out, NF, 352);
    CHECK(memcmp(in, out, NF * 2 * sizeof(float)) == 0, "disabled path altered the signal");

    printf("T2 below threshold: flat magnitude (LR4 allpass), delayed N-1 frames\n");
    {
        setup(-12, 300);
        const float fl[] = {30, 50, 100, 150, 300, 1000, 8000};
        double worst = 0;
        for (size_t k = 0; k < sizeof fl / sizeof fl[0]; ++k) {
            setup(-12, 300);
            const size_t n = (size_t)(FS * 1.0);
            for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.1f * sinf(2 * M_PI * fl[k] * i / FS);
            memcpy(out, in, n * 2 * sizeof(float));
            run_blocks(out, n, 352);
            const size_t s0 = (size_t)(FS * 0.5), len = (size_t)(FS * 0.4);
            for (size_t i = 0; i < len; ++i) m[i] = out[2 * (s0 + i)];
            const double a = goertzel_amp(m, len, fl[k]);
            worst = fmax(worst, fabs(db(a / 0.1)));
        }
        printf("  worst magnitude deviation 30 Hz..8 kHz: %.4f dB; latency %u frames (%.2f ms)\n", worst, S.N - 1, 1000.0 * (S.N - 1) / FS);
        CHECK(worst < 0.05, "below-threshold magnitude not flat (%.4f dB)", worst);
    }

    printf("T3 hard guarantee: applied gain * delayed bass-band peak <= threshold, every sample\n");
    {
        srand(7);
        const float thr_db = -12.0f, thr = powf(10, thr_db / 20);
        setup(thr_db, 300);
        for (size_t i = 0; i < NF; ++i) {
            const float t = i / FS;
            float env = (fmodf(t, 0.5f) < 0.12f) ? 1.0f : 0.25f;  /* kick-like bursts */
            float v = env * (0.7f * sinf(2*M_PI*45*t) + 0.5f * sinf(2*M_PI*70*t) + 0.3f * sinf(2*M_PI*110*t))
                      + 0.1f * ((float)rand() / RAND_MAX - 0.5f);
            in[2*i] = v; in[2*i+1] = 0.8f * v;
        }
        /* Independent LR4 lowpass of the input = detector signal. Applied gain = S.env after each frame. */
        float *inL = malloc(NF * sizeof(float)), *inR = malloc(NF * sizeof(float)), *lowL = malloc(NF * sizeof(float)), *lowR = malloc(NF * sizeof(float));
        for (size_t i = 0; i < NF; ++i) { inL[i] = in[2*i]; inR[i] = in[2*i+1]; }
        lr4_lp(inL, lowL, NF, 150); lr4_lp(inR, lowR, NF, 150);
        memcpy(out, in, NF * 2 * sizeof(float));
        const size_t Dd = S.N - 1;
        float worst = 0, in_peak = 0, maxgr = 0;
        for (size_t i = 0; i < NF; ++i) {
            abl_lite_process(&S, out + 2 * i, 1);
            if (i >= Dd + 4000) {
                const size_t j = i - Dd;
                worst = fmaxf(worst, S.env * fmaxf(fabsf(lowL[j]), fabsf(lowR[j])));
                in_peak = fmaxf(in_peak, fmaxf(fabsf(lowL[j]), fabsf(lowR[j])));
                maxgr = fmaxf(maxgr, -db(S.env));
            }
        }
        printf("  input bass peak %.2f dBFS -> limited bass component %.4f dBFS (threshold %.1f); max gain reduction %.1f dB\n", db(in_peak), db(worst), thr_db, maxgr);
        CHECK(worst <= thr * 1.0005f, "bass component %.5f exceeds threshold %.5f", worst, thr);
        /* Real-world check: measure bass actually present in the output with an independent filter. */
        float *oL = malloc(NF * sizeof(float)), *oLl = malloc(NF * sizeof(float));
        for (size_t i = 0; i < NF; ++i) oL[i] = out[2*i];
        lr4_lp(oL, oLl, NF, 150);
        float op = 0; for (size_t i = 4000; i < NF; ++i) op = fmaxf(op, fabsf(oLl[i]));
        printf("  independent bass-band measurement of the actual output: peak %.2f dBFS (threshold %.1f)\n", db(op), thr_db);
        /* Energy near split_hz leaks through the HP branch (LR4 HP is only -11 dB at 0.73*fc), so the real bass peak can sit a few dB above the ceiling. */
        CHECK(op <= thr * 1.41f, "actual output bass peak %.2f dBFS more than 3 dB above threshold", db(op));
        free(inL); free(inR); free(lowL); free(lowR); free(oL); free(oLl);
    }

    printf("T4 steady 50 Hz sine at 0.9: level, ripple, harmonic distortion\n");
    {
        setup(-12, 300);
        const size_t n = NF;
        for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2 * M_PI * 50 * i / FS);
        memcpy(out, in, n * 2 * sizeof(float));
        run_blocks(out, n, 352);
        const size_t start = (size_t)(FS * 1.0), len = (size_t)(FS * 1.0); /* 50 whole cycles */
        for (size_t i = 0; i < len; ++i) m[i] = out[2 * (start + i)];
        const double f1 = goertzel_amp(m, len, 50);
        double h = 0; for (int k = 2; k <= 8; ++k) { double a = goertzel_amp(m, len, 50.0 * k); h += a * a; }
        float lo, hi; lo = 9, hi = -9; for (size_t i = 0; i < len; ++i) { lo = fminf(lo, m[i]); hi = fmaxf(hi, m[i]); }
        lr4_lp(m, tmp, len, 150);
        printf("  fundamental %.2f dBFS (in %.2f), THD(2..8) %.1f dB, out peak %.2f dBFS\n", db(f1), db(0.9f), db(sqrt(h) / f1), db(fmaxf(hi, -lo)));
        CHECK(f1 > 0.22 && f1 < 0.28, "steady level %.3f not near the -12 dBFS ceiling", f1);
    }

    printf("T5 highs untouched while bass is limited (50 Hz @0.9 + 2 kHz @0.1)\n");
    {
        setup(-12, 300);
        const size_t n = NF;
        for (size_t i = 0; i < n; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2*M_PI*50*i/FS) + 0.1f * sinf(2*M_PI*2000*i/FS);
        memcpy(out, in, n * 2 * sizeof(float));
        run_blocks(out, n, 352);
        const size_t start = (size_t)(FS * 1.0), len = (size_t)(FS * 1.0);
        for (size_t i = 0; i < len; ++i) m[i] = out[2 * (start + i)];
        const double a = goertzel_amp(m, len, 2000);
        printf("  2 kHz: in %.3f out %.3f  (%.3f dB)\n", 0.1, a, db(a / 0.1));
        CHECK(fabs(db(a / 0.1)) < 0.2, "high band changed by %.3f dB", db(a / 0.1));
    }

    printf("T6 attack/recovery after a burst\n");
    {
        setup(-12, 300);
        size_t rec = 0; int in_burst = 1; size_t burst_end = (size_t)(FS * 1.0);
        float minenv = 1;
        for (size_t i = 0; i < (size_t)(FS * 4); ++i) {
            const float a = (i < burst_end) ? 0.9f : 0.08f;
            float fr[2] = { a * sinf(2*M_PI*50*i/FS), a * sinf(2*M_PI*50*i/FS) };
            abl_lite_process(&S, fr, 1);
            if (i < burst_end) minenv = fminf(minenv, S.env);
            else if (!rec && S.env > 0.944f) rec = i - burst_end;
            (void)in_burst;
        }
        printf("  max gain reduction %.2f dB; gain back within 0.5 dB after %.0f ms (release 300 ms, hold 20 ms)\n", -db(minenv), 1000.0 * rec / FS);
        CHECK(rec > 0, "never recovered");
    }

    printf("T7 sustained RMS limiter: noise at -10 dBFS RMS, limit -20 dBFS\n");
    {
        abl_lite_init(&S, FS);
        abl_lite_config_t c; abl_lite_default_config(&c);
        c.enabled = true; c.threshold_dbfs = 0; c.rms_limit_enabled = true; c.rms_limit_dbfs = -20; c.rms_window_s = 2;
        abl_lite_set_config(&S, &c);
        srand(3);
        const size_t n = (size_t)(FS * 20); double acc = 0; size_t cnt = 0;
        float blk[352 * 2];
        for (size_t o = 0; o < n; o += 352) {
            for (int i = 0; i < 352 * 2; ++i) { float u = 0; for (int k = 0; k < 6; ++k) u += (float)rand() / RAND_MAX - 0.5f; blk[i] = u * 0.316f * 0.7071f * 1.0f; }
            abl_lite_process(&S, blk, 352);
            if (o > (size_t)(FS * 14)) for (int i = 0; i < 352 * 2; ++i) { acc += blk[i] * blk[i]; cnt++; }
        }
        float b, r; abl_lite_get_stats(&S, &b, &r);
        printf("  settled output RMS %.1f dBFS, max RMS gain reduction %.1f dB\n", 10 * log10(acc / cnt), r);
        CHECK(fabs(10 * log10(acc / cnt) + 20.0) < 2.0, "RMS limiter did not settle near -20 dBFS");
    }

    printf("T8 stress: random block sizes, NaN/Inf inputs, full-scale noise\n");
    {
        setup(-12, 300);
        srand(11); int bad = 0;
        float blk[512 * 2];
        for (int it = 0; it < 4000; ++it) {
            size_t nfr = 1 + rand() % 512;
            for (size_t i = 0; i < nfr * 2; ++i) blk[i] = 2.0f * ((float)rand() / RAND_MAX - 0.5f) * 2.0f;
            if (it % 500 == 0) blk[0] = NAN;
            if (it % 777 == 0) blk[1] = INFINITY;
            abl_lite_process(&S, blk, nfr);
            for (size_t i = 0; i < nfr * 2; ++i) if (!isfinite(blk[i])) bad++;
        }
        CHECK(bad == 0, "%d non-finite outputs", bad);
    }

    printf("T9 config change while running (enable -> disable -> enable)\n");
    {
        setup(-12, 300);
        abl_lite_config_t c; abl_lite_default_config(&c); c.enabled = true;
        float blk[352 * 2]; int bad = 0;
        for (int it = 0; it < 300; ++it) {
            for (int i = 0; i < 352; ++i) blk[2*i] = blk[2*i+1] = 0.5f * sinf(2*M_PI*60*(it*352+i)/FS);
            if (it == 100) { c.enabled = false; abl_lite_set_config(&S, &c); }
            if (it == 200) { c.enabled = true; c.threshold_dbfs = -20; abl_lite_set_config(&S, &c); }
            abl_lite_process(&S, blk, 352);
            for (int i = 0; i < 704; ++i) if (!isfinite(blk[i]) || fabsf(blk[i]) > 1.0f) bad++;
        }
        CHECK(bad == 0, "bad samples after reconfiguration");
    }

    {
        setup(-12, 300);
        for (size_t i = 0; i < NF; ++i) in[2*i] = in[2*i+1] = 0.9f * sinf(2*M_PI*50*i/FS) + 0.1f * sinf(2*M_PI*2000*i/FS);
        memcpy(out, in, NF * 2 * sizeof(float));
        struct timespec t0, t1; clock_gettime(CLOCK_MONOTONIC, &t0);
        run_blocks(out, NF, 352);
        clock_gettime(CLOCK_MONOTONIC, &t1);
        double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / (double)NF;
        printf("\nInfo: host speed %.0f ns/frame (x86, NOT representative of ESP32-S3)\n", ns);
    }

    printf("\n%s (%d failures)\n", g_fail ? "TESTS FAILED" : "ALL TESTS PASSED", g_fail);
    return g_fail ? 1 : 0;
}

#pragma once
/*
 * ABL-lite: bass-band look-ahead limiter + optional sustained-RMS limiter.
 *
 * Runs on the FINAL output signal (after AirPlay volume, before the output
 * soft limiter / DAC quantisation), so thresholds are real dBFS at the DAC.
 * It is a simplified, measurement-free relative of the idea B&O describe for
 * ABL: when the signal demands too much from the bass path, pull back only
 * the bass band. It does NOT model driver excursion or voice-coil heating.
 *
 *   low  = LR4 lowpass(x)                (split_hz)
 *   high = LR4 highpass(x)               (LR4 low + high = flat-magnitude allpass)
 *   y    = high + g * low                (g <= 1, only the bass band is scaled)
 *
 * The ceiling is exact for the LR4 low band. Energy near split_hz also passes
 * through the high branch (LR4 HP is only about -11 dB at 0.73*split_hz), so a
 * broadband bass-heavy signal can measure up to ~2-3 dB above the ceiling.
 *
 * Note: with g = 1 the output is the input passed through the LR4 allpass
 * (flat magnitude, phase rotation around/below split_hz), delayed by the
 * look-ahead. A subtractive split (x - low) was rejected: it keeps most of
 * the bass in the "high" band because of the lowpass phase shift.
 *
 * g comes from a stereo-linked peak detector on `low`, a sliding-window
 * minimum over the look-ahead window (safe attack bound), then a hold +
 * one-pole release that never exceeds the active minimum. Latency is
 * lookahead - 1 frames (~2 ms at 44.1 kHz), only while enabled.
 */
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ABL_LITE_MAX_LOOKAHEAD 128U /* power of two */

typedef struct {
    bool  enabled;
    float split_hz;         /* 80..300   bass band upper edge                     */
    float threshold_dbfs;   /* -40..0    max bass-band peak at the DAC output     */
    float release_ms;       /* 50..2000  gain recovery time constant              */
    float hold_ms;          /* 0..100    keep gain down this long after a peak    */
    bool  rms_limit_enabled;
    float rms_limit_dbfs;   /* -40..0    max sustained full-band RMS (thermal)    */
    float rms_window_s;     /* 0.5..10   RMS averaging time constant              */
} abl_lite_config_t;

typedef struct { float b0, b1, b2, a1, a2; } abl_lite_bq_t;
typedef struct { float z1, z2; } abl_lite_bqs_t;

typedef struct abl_lite {
    float fs;

    /* Control -> audio hand-off (single writer, seqlock). */
    _Atomic uint32_t cfg_seq;
    atomic_flag cfg_writer_lock;
    _Atomic uint32_t cfg_enabled_q;
    _Atomic uint32_t cfg_split_hz_q;
    _Atomic uint32_t cfg_threshold_dbfs_q;
    _Atomic uint32_t cfg_release_ms_q;
    _Atomic uint32_t cfg_hold_ms_q;
    _Atomic uint32_t cfg_rms_limit_enabled_q;
    _Atomic uint32_t cfg_rms_limit_dbfs_q;
    _Atomic uint32_t cfg_rms_window_s_q;
    uint32_t applied_seq;
    abl_lite_config_t cfg;

    /* Derived (audio task only). */
    abl_lite_bq_t lp, hp;
    float thr_lin, rel_alpha, rms_ms_alpha, rms_limit_lin;
    uint32_t hold_samples, N;

    /* State (audio task only). */
    bool primed;
    abl_lite_bqs_t lp1[2], lp2[2], hp1[2], hp2[2];
    float dl_h[2][ABL_LITE_MAX_LOOKAHEAD];
    float dl_l[2][ABL_LITE_MAX_LOOKAHEAD];
    uint32_t wpos;
    uint32_t dq_idx[ABL_LITE_MAX_LOOKAHEAD];
    float    dq_val[ABL_LITE_MAX_LOOKAHEAD];
    uint32_t dq_head, dq_count, tick;
    float env;
    uint32_t hold;
    float ms, g_rms;

    /* Diagnostics: max gain reduction (dB, >= 0) since last read. */
    _Atomic uint32_t stat_bass_gr_q;
    _Atomic uint32_t stat_rms_gr_q;
} abl_lite_t;

void abl_lite_default_config(abl_lite_config_t *cfg);
void abl_lite_init(abl_lite_t *s, float sample_rate);
void abl_lite_reset(abl_lite_t *s);

/* Task context only (not ISR). Values are clamped to the ranges above. */
void abl_lite_set_config(abl_lite_t *s, const abl_lite_config_t *cfg);

/* Audio task only. In-place, interleaved stereo float, normalised +-1.0.
 * Disabled -> returns immediately and leaves the buffer untouched. */
void abl_lite_process(abl_lite_t *s, float *interleaved, size_t frames);

/* Any task. Returns max gain reduction (dB) since the previous call and resets it. */
void abl_lite_get_stats(abl_lite_t *s, float *bass_gr_db, float *rms_gr_db);

#ifdef __cplusplus
}
#endif

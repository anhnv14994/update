# HihiFi Firmware — Engineering Notes

## Platform and audio path
- Target: ESP32-S3-N16R8, ESP-IDF 5.2.7, 240 MHz, 44.1 kHz stereo.
- One audio block is 352 samples/channel (about 7.98 ms).
- Flow: AirPlay/RAOP RTP → ALAC decode → raw audio queue → DSP queue → I2S/PCM5102A.
- RTP receive/decode task is pinned to Core 0. Audio output (priority 4) and DSP (priority 3) run on Core 1.
- PCM5102A XSMT soft-mute is controlled by GPIO12; keep DAC muted until the first successful I2S write.

## DSP contracts to preserve
- Character has two source bands: Stage 1 80–450 Hz (low-mid/body, H2); Stage 2 250 Hz–1.4 kHz (vocal core, H2/H3). The 250–450 Hz overlap is intentional. Do not add a third stage or alter preset/NVS layouts without an explicit migration plan.
- HF V2 A/B are transient refinement paths (A: 2–5 kHz, B: 5–10 kHz); HF Air H2 is a separate harmonic path.
- V8 P1/P2 share existing Character bands; P3 controls the combined generated-harmonic residual only. These are not substitutes for PEQ.
- Drift correction uses lightweight Sample Slip + Crossfade; do not add long FIR/polyphase resampling or FFT work to the real-time path without profiling and listening validation.
- PEQ UI graph plots PEQ + High Shelf only. It does not include Character, Spatial, Adaptive Sub Bass, amplifier response, or room acoustics.

## V8.4 baseline
- Adaptive Sub Bass follows normalized AirPlay volume directly: full configured boost at or below 30%, linear taper from 30–50%, and 0 dB at/above 50%.
- Bass-only compensation uses the existing low-pass path around 110 Hz; maximum boost is configurable from 0–5 dB and smoothed. No SPL measurement is required.
- Legacy SPL-related NVS/API fields remain only for saved-preset compatibility; do not reintroduce SPL calibration into the active algorithm.
- Optional ABL-lite is integrated under components/abl_lite and defaults OFF (Kconfig). It is a separate output limiter, not the Adaptive Sub Bass loudness curve; enabling it adds about 2 ms look-ahead.

## V8.5 RTP recovery change
- Per-hole resend retry interval: 50 ms (previously 250 ms).
- Global resend request pacing: at least 20 ms between control requests.
- Keep missing-frame playout grace at 100 ms, maximum resend range at 8 packets, late tolerance at 20 ms, and hole scan at 96 frames.
- Goal: improve the chance of recovering missing RTP packets before the receiver inserts silence, without changing PCM/DSP processing or downstream scheduling.
- Track 5-second RTP counters: gap events/frames, resend requests/frames, recovered, stale, late, ALAC errors, and silence. Silence should trend toward zero; recovered should track gap frames. Do not infer packet loss solely from `udp` because resend packets are also counted as audio frames.

## Validation and benchmark rules
- Compare on the same firmware commit, board, track/time range, preset, AirPlay volume, and enabled DSP stages.
- Record `dsp_avg/max`, frame budget, underruns, pads, drops, overruns, DSP drops, DMA lead, RTP recovery counters, and audible result.
- `dsp_max` can include task pre-emption; interpret it alongside sustained average, output queue/DMA lead, and underrun counters. Output callback wall time includes I2S/DMA waiting and is not pure CPU time.
- Reject changes that create repeatable crackle, clicks, silence insertion, underruns, overruns, or loss of DMA lead.
- Source review is not a firmware build. Record build, flash, and hardware listening results separately.

## Historical references condensed
- V7.1 documented HF V2 A/B experiments and a controlled ESP32-S3 benchmark matrix.
- V7.2 documented the Character voicing/real-time guardrails and Sample Slip + Crossfade preference.
- V8 documented P1/P2/P3 harmonic-control contracts, neutral/bypass behavior, preset/NVS compatibility, and the need for device validation.
- The exported ABL-lite patch is archival; the integrated source under components/abl_lite is authoritative.


## V8.5.1 stability and profile persistence
- Keep `v8.5-rtp-recovery` as the protected stable baseline; V8.5.1 changes are isolated to its development branch.
- Character Profile A (Nearfield), B (Room), and Custom have a persistent active identity. Nearfield and Room snapshots are stored independently in NVS keys `char_near` and `char_room`; active identity is `char_active`.
- Character/HF/V8/Adaptive Sub Bass/Spatial edits auto-save to the currently selected A/B snapshot. PEQ Sound Presets remain separately saved by `Save preset`; Reset preset must not delete Character profile snapshots.
- Wi-Fi failure fallback, OTA receive abort/size checks, ESP32-S3 I2S GPIO validation, delayed OTA confirmation, and chunked web-log reads are part of the V8.5.1 stability hardening.
- RAOP/HTTP malformed-request guards are also part of V8.5.1. Do not modify RTP recovery, I2S output signal flow, PEQ coefficients, or the real-time PCM pipeline while addressing these reliability issues.
- Verification status must distinguish source review, ESP-IDF build, host ASan/fuzz tests, target flash, and on-device playback. None should be implied by another.

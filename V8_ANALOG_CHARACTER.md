# Analog Character V8 — Design Contract

Status: **Experimental branch / design baseline**
Branch: `v8-analog-character`
Parent: `v7.6-legacy-ema-drift-f32`
Parent commit: `6bfa87465a28f4b73f386872495bcf77d01303b8`

## 1. Mission

Improve the existing Analog Character sound quality through three narrowly scoped upgrades:

1. **P3 — Global Harmonic Budget**: coordinate the total generated harmonic residual across existing stages.
2. **P1 — Dynamic Harmonic Control**: improve level/transient-dependent control of H2/H3 without adding a new nonlinear stage.
3. **P2 — Frequency-dependent Saturation**: refine how existing low-mid and vocal-core stages contribute H2/H3.

P4 (level compensation) is explicitly out of scope. Character is expected to remain enabled in normal listening, and its default voicing must not be altered.

## 2. Non-negotiable compatibility rules

- Treat parent commit `6bfa87465a28f4f73f386872495bcf77d01303b8` as immutable reference behavior.
- Do not change the existing V7.6 preset values, Character parameters, NVS layout, NVS version, or default enabled/disabled states as part of V8 algorithm work.
- Do not silently migrate or rewrite user presets.
- All V8 features must initially be **neutral/bypassed**. With V8 features disabled, output must be bit-identical where practical, or otherwise demonstrably null-equivalent within floating-point rounding.
- A/B controls must be runtime-only during experimentation. Do not persist experimental flags in the existing Character NVS blob.
- Keep a clean way to disable each V8 feature independently and disable all V8 features immediately.
- Do not merge V8 into the stable branch until listening A/B and performance validation show a clear improvement.

## 3. Existing V7.6 architecture to preserve

Source of truth: `components/dsp_engine/dsp_engine.c`.

Current Character core:
- Two parallel source-band stages; no third processing stage:
  - Stage 1: 80–450 Hz, low-mid/body, H2.
  - Stage 2: 250 Hz–1.4 kHz, vocal core, H2 + controllable H3.
- Existing first-order polynomial ADAA residual functions:
  - `character_adaa_even_residual()`
  - `character_adaa_poly_residual()`
- Each stage uses HPF + LPF, mean-square tracking, cached previous sample/power/gain, and bounded harmonic gain control.
- The two stage residuals are summed and pass through one shared 15 Hz residual HPF.
- Existing controls include IM Guard, optional Harmonic Interaction, optional Dynamic Saturation, and a mild supply-sag analogue.
- HF transient/Air processing is a separate existing path and is not to be redesigned by this work.

The overlap at 250–450 Hz is intentional and must be preserved unless a measured/listening test proves otherwise.

## 4. V8 feature contracts

### P3 — Global Harmonic Budget (implement first)

Purpose: prevent the *combined* generated harmonic residual from becoming excessive when multiple existing stages are active.

Requirements:
- Operate on the summed generated residual, not on the dry programme signal.
- Coordinate both channels with a stereo-linked control so the stereo image does not wander.
- Use lightweight time-domain energy/envelope tracking; **no FFT**.
- Apply a bounded, smoothed gain to the generated residual only.
- Avoid block-boundary gain jumps, pumping, or transient flattening.
- Establish a neutral threshold/maximum range from measured baseline data; do not guess a voicing change.
- Keep the feature bypassed by default until A/B is complete.

### P1 — Dynamic Harmonic Control

Purpose: improve how existing H2/H3 generation responds to level and transient density.

Requirements:
- Reuse current per-stage mean-square detectors and cached state wherever possible.
- Add only the minimum detector state needed for attack/release or transient-aware control.
- Preserve H2 as the main warmth component; keep H3 subordinate and bounded.
- Avoid extra per-sample transcendental functions, divisions, allocations, locks, or logging.
- No new nonlinear processing stage.

### P2 — Frequency-dependent Saturation

Purpose: coordinate harmonic contribution by source band, retaining low-mid body without making vocal core muddy or upper-mid harsh.

Requirements:
- Reuse the two existing source bands and their current HPF/LPF filters.
- Refine stage weighting and H2/H3 allocation; do not add a third stage or extra filter cascade.
- Preserve the current 250–450 Hz overlap.
- Avoid static EQ changes; this is harmonic allocation, not a replacement for PEQ.
- Keep all existing Character preset coefficients unchanged as the neutral baseline.

## 5. Resource budget

The initial engineering target is:
- Additional CPU: target <=10% of the existing Character core at the same input, sample rate, and preset.
- Additional state: target <1 KB internal RAM.
- No additional PSRAM buffers.
- No FFT, oversampling, long FIR/polyphase resampling, convolution, or extra audio buffering.
- No new per-sample `powf()`, `expf()`, `logf()`, `tanhf()`, or floating-point division.
- Control coefficients should be derived once per audio block where possible; sample-loop work should be simple multiplies/adds/clamps.

These are budgets, not claims of achieved performance. Actual cycle counts must be measured on ESP32-S3 at 240 MHz.

## 6. Validation gates

Every P1/P2/P3 change must pass all gates before being considered:
1. **Neutral bypass**: V8 feature OFF matches V7.6 baseline (null comparison / exact code-path equivalence).
2. **Independent A/B**: test P3, P1, P2 individually, then combinations.
3. **Audio integrity**: no crackle, ticks, rột/rè, dropouts, NaN/Inf, DC buildup, or unstable state after track/stream reset.
4. **Signal safety**: no unexpected peak increase or limiter overload; generated residual remains bounded.
5. **Performance**: measure cycles per block and worst-case execution at the same settings; no underrun regressions.
6. **Listening**: level-matched A/B on vocal, acoustic, dense pop, and bass-heavy material.
7. **Preset invariance**: no existing preset or stored Character parameter changes as a side effect.

Do not accept a feature solely because it increases harmonic energy or sounds louder.

## 7. Implementation order

- [x] Create isolated V8 branch from the exact V7.6 commit.
- [x] Add this design contract before DSP modifications.
- [x] Add P3 measurement instrumentation behind a runtime-only, default-OFF gate.
- [x] Expose P3 meter controls/metrics through a non-persistent runtime API and HTTP endpoint.
- [ ] Use captured baseline measurements to define the P3 control threshold and smoothed residual gain (not implemented yet).
- [ ] Implement P1 behind its own default-OFF gate.
- [ ] Implement P2 behind its own default-OFF gate.
- [ ] Run independent and combined A/B tests.
- [ ] Update this document with measured costs, exact algorithm behavior, test results, and remaining risks.

## 8. Current V8 implementation status

### P3 measurement groundwork (implemented)
- Runtime-only meter defaults OFF and is not stored in NVS.
- HTTP endpoint: `GET /api/dsp/character_v8_p3` returns `enabled`, `blocks`, `dry_rms`, `harmonic_rms`, and `harmonic_to_dry_pct`.
- Enable/disable with `POST /api/dsp/character_v8_p3` and JSON body `{"enabled":true}` or `{"enabled":false}`.
- `dry_rms` is measured post-PEQ and before Character. `harmonic_rms` is the sample-wise sum of the two-stage core residual after the shared 15 Hz HPF and existing sag gain, plus the separate HF Air H2 contribution. HF A/B transient emphasis is deliberately excluded.
- `harmonic_to_dry_pct` is a time-domain generated-residual RMS ratio, not a standards-based THD/THD+N measurement.
- The meter does not modify PCM samples. When OFF, the only V8 work is one atomic flag read per PCM block; the per-sample measurement accumulators are skipped.
- This is measurement only, **not yet the P3 limiter/budget controller**. Do not describe it as a completed Global Harmonic Budget until the control stage is implemented and validated.

## 9. Explicit non-goals

- No P4 loudness compensation.
- No default voicing or preset changes.
- No new Stage 3.
- No new UI redesign in the first algorithm pass.
- No claims of tube-amplifier physical accuracy; this is a perceptual harmonic-shaping model.
- No merge to V7.6/stable before all validation gates pass.

## 10. Change log

### Initial branch setup
- Forked from V7.6 commit `6bfa87465a28f4b73f386872495bcf77d01303b8`.
- No DSP source files changed at branch creation.

### P3 measurement groundwork
- Added a runtime-only, default-OFF harmonic meter in `components/dsp_engine/dsp_engine.c`; it measures the summed low-mid/vocal-core residual plus HF Air H2, excluding HF A/B transient emphasis.
- Added the non-persistent C API in `components/dsp_engine/dsp_engine.h` and GET/POST endpoint `/api/dsp/character_v8_p3` in `main/dsp_api.c`.
- No preset, NVS, PEQ, ADAA, harmonic coefficient, or PCM output behavior was intentionally changed.
- P3 budget threshold/controller is still pending captured baseline measurements.

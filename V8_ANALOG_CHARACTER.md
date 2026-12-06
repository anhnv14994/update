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
- Experimental controls change at runtime for A/B. Persist them only through the companion per-preset V8 blob in `dsp_opts`; do not add fields to the legacy Character NVS blob or base preset blob.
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
- [x] Add P3 block-rate RMS measurement and runtime-only controls.
- [x] Implement P3 linked harmonic-only gain controller behind a default-OFF gate.
- [x] Implement P1 transient-aware H2/H3 control behind a default-OFF gate.
- [x] Implement P2 two-band cross-allocation behind a default-OFF gate.
- [ ] Capture baseline metrics on ESP32-S3 and tune the P3 budget from real playback data.
- [ ] Benchmark P1, P2 and P3 independently and together on ESP32-S3 @ 240 MHz.
- [ ] Run level-matched listening A/B and verify preset invariance.
- [ ] Build/flash and confirm no crackle, dropout, reset-state or NVS regressions.

## 8. Current V8 implementation status

### Runtime controls and compatibility

- Initial V8 prototype: P1/P2/P3 default OFF. V8.2 now binds P1/P2 defaults to Tube/British Character profiles; see section 16.
- P1/P2 strengths default to 50%; P3 budget defaults to 25% and maximum residual reduction to 30%. These are **provisional experiment defaults**, not tuned voicing values.
- The DSP engine uses process-local atomics for the active V8 controls. The DSP API persists the configuration in a companion, versioned `v8_<preset>` blob under `dsp_opts`; the legacy Character NVS blob and base preset blob layouts remain unchanged.
- Existing V7.6 Character presets, filter coefficients, ADAA functions, two source bands, overlap, PEQ and output pipeline are unchanged.
- P1/P2 control amounts ramp using existing block smoothing. Their H2/H3 cuts are combined additively and capped together at 20% (H2) / 30% (H3), rather than multiplying two attenuation factors.
- P2 snapshots both stage mean-square envelopes before either stage is updated for the current sample, avoiding a control result that depends on the order of the stage loop. It calculates the cross-band dominance difference once per channel and only attenuates the less-active side.
- The existing V7.6 IM Guard, Dynamic Saturation and Harmonic Interaction remain one shared, bounded harmonic-scale control (0.65–1.25 when the optional dynamic/interaction controls are active).
- P3 measures the actual summed core + HF Air harmonic residual after P1/P2. It therefore responds to their combined result and only adds global attenuation when that measured ratio exceeds the configured budget; it is not a fixed extra cut.
- HF A/B are transient emphasis paths, not generated harmonics, so they are intentionally outside the P3 harmonic-only budget. Dynamic Loudness remains downstream of P3 and must be held constant during level-matched Character A/B tests.
- When both the P3 controller and meter are OFF, the audio task clears stored RMS envelopes so a later P3 session cannot act on stale measurements. P3 gain uses a single stereo-linked gain ramp applied only to generated harmonic residual.

### P3 — Global Harmonic Budget (implemented, requires device tuning)

- Uses previous-block linked RMS envelopes and a configurable harmonic RMS / dry RMS budget.
- Reduces the combined low-mid/vocal-core residual plus HF Air H2; leaves dry programme and HF A/B transient emphasis untouched.
- Attack/release are block-smoothed. Maximum reduction is capped by `p3_max_reduction_pct`.
- P3 meter remains independently switchable and reports the **pre-budget, block-smoothed** generated-residual RMS ratio using the same dry/harmonic envelopes as the controller. Allow several blocks to settle after enabling it.
- The metric is a time-domain generated-residual RMS ratio, not standards-based THD/THD+N.
- Budget default 25% and reduction cap 30% are merely safe test starting points. Capture the meter data before deciding final values.

### P1 — Dynamic Harmonic Control (implemented; V8.2 profile-bound)

- Reuses the existing two stage source filters and slow mean-square detectors.
- Adds fast/slow absolute-level followers per existing stage to identify fast attacks.
- During transient-heavy portions, proportionally reduces generated H2 slightly and H3 more strongly; it does not add a new nonlinear stage or filter.
- P1 strength is runtime configurable from 0–100%. Its reduction is coordinated with P2 by the shared H2/H3 attenuation ceiling described above.

### P2 — Frequency-dependent Saturation (implemented; V8.2 profile-bound)

- Reuses the existing Stage 1 (80–450 Hz) and Stage 2 (250 Hz–1.4 kHz) mean-square envelopes.
- Applies relative cross-band allocation: only the less-active source band yields in proportion to the difference between normalized Stage 1 and Stage 2 activity. When both bands are similarly active, P2 does not cut both stages.
- Preserves the 250–450 Hz overlap and adds no filters or processing stage.
- P2 strength is runtime configurable from 0–100%. Both source-band envelopes are snapshotted before either stage updates, so Stage 1 and Stage 2 do not observe different sample-time states.

### HTTP API

Read the complete runtime configuration and latest P3 metrics:

`GET /api/dsp/character_v8`

Update any subset of the following fields with POST JSON (omitted fields remain unchanged):

```json
{
  "p1_enabled": true,
  "p1_strength_pct": 50,
  "p2_enabled": false,
  "p2_strength_pct": 50,
  "p3_enabled": false,
  "p3_budget_pct": 25,
  "p3_max_reduction_pct": 30,
  "p3_meter_enabled": true
}
```

Validation ranges: P1/P2 strength 0–100; P3 budget 5–80; maximum harmonic reduction 0–50. API changes apply immediately; use **Save preset** to persist P1/P2/P3 values in that preset's V8 NVS blob. The P3 Meter enable and counters remain runtime diagnostics and reset after reboot.

Suggested first device pass (P1/P2/P3 processing remains OFF):
1. Read `GET /api/dsp/character_v8` and confirm all three processing switches are `false`.
2. Enable only the meter with `POST /api/dsp/character_v8` body `{"p3_meter_enabled":true}`.
3. Play representative tracks at a fixed volume and collect `dry_rms`, `harmonic_rms` and `harmonic_to_dry_pct` over several blocks/tracks.
4. Keep P3 controller OFF until the measured baseline is reviewed. Then A/B P3, P1 and P2 one at a time; do not enable all three for the first listening test.

The legacy `/api/dsp/character_v8_p3` meter endpoint remains available for meter-only GET/POST use.

### Validation status

- Code and route changes have been reviewed at source level.
- No firmware build, CI run, hardware benchmark, or listening A/B has yet been completed for this V8 head.
- Do not treat the implementation as release-ready until all validation gates below pass.

## 9. Explicit non-goals

- No P4 loudness compensation.
- No PEQ coefficients or base DSP preset definitions are changed by the AHC profile-binding pass.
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

### Combined-layer interaction audit
- Source review found P1 and P2 were multiplying independent H2/H3 attenuation factors on the same coefficients. Their cuts are now combined additively with aggregate limits of 20% H2 and 30% H3.
- P2 now reads a pre-stage snapshot of both RMS envelopes, removing stage-loop-order asymmetry. Its cross-allocation is mutually exclusive: the less-active band yields while similarly active bands are left alone, instead of attenuating both sides together.
- P3 remains the final stereo-linked generated-harmonic controller and uses the resulting combined residual measurement. HF A/B transient emphasis and downstream Dynamic Loudness are explicitly documented as outside that harmonic-only budget.
- P3 meter now reports the same smoothed dry/harmonic envelopes used by the controller, preventing a mismatch between the displayed ratio and the controller's threshold decision.
- Hardware listening/performance validation is still required; the ceilings are engineering guardrails, not claims of optimal voicing.

### P1–P3 runtime algorithm pass
- Added runtime-only P1 transient shaping and P2 cross-band harmonic allocation; both default OFF and use the existing two stages.
- Added P3 stereo-linked residual budget controller; default OFF, with configurable threshold and maximum attenuation.
- Added unified GET/POST endpoint `/api/dsp/character_v8` for runtime A/B and P3 measurement.
- No preset coefficients, Character parameter persistence, NVS structures/versions, or factory presets were changed.
- Hardware build, cycle benchmark, and listening A/B remain outstanding.

## 11. Five-level UI and Character profile binding

The web UI exposes P1, P2 and P3 as six positions: **OFF, 1, 2, 3, 4, 5**, matching the existing Analog Character level controls. Percentages remain internal to the runtime API and DSP coefficients; they are not presented as user-facing adjustment controls.

- P1/P2 level mapping: OFF, 20, 40, 60, 80, 100 internal strength.
- P3 level mapping: OFF; then harmonic budget / maximum residual reduction = 40/10, 32/15, 26/20, 22/25, 18/30.
- Tube Warm and British Natural profiles now default P1/P2/P3 to OFF. Per-preset saved experimental values remain independently restorable.
- Selecting Tube/British applies its factory V8 defaults when no saved custom state overrides them. On reboot/preset load, the API restores the saved per-preset V8 blob; exact V8.0 factory-default ON tuples are migrated OFF once.
- Manually changing any P1/P2/P3 level changes the Character profile label to Custom. The P3 Meter remains independent and does not change the selected profile.
- The percentage fields in `/api/dsp/character_v8` are retained for compatibility with the DSP engine; the UI translates the five-level controls into those internal values.



## 12. Runtime performance pass 1

- P2 no longer copies the two stages' left/right mean-square values into a temporary 2x2 array before comparing them. It reads the same four state values directly before either stage updates, retaining per-sample tracking and stage-order independence.
- P2 Stage 2 reuses the shared lower-band weight for its H2 and H3 cuts, removing one repeated multiply per channel. The expression is algebraically equivalent; only normal last-bit floating-point rounding may differ.
- No filter coefficients, ADAA transfer functions, Character voicing, HF path, PEQ, output path, RTP, ring buffers, drift correction, presets, or NVS structures were changed.
- This is a source-level optimization only. Firmware build, device benchmark, underrun validation, and listening A/B are still required before claiming a measured millisecond improvement.



## 13. Character/HF inner-loop performance pass

- **HF V2 stereo-link path:** in steady stereo-linked mode, per-channel A-fast and B-fast/slow followers are not consumed by the linked transient controls. Their per-sample updates are skipped. Per-channel A-slow remains active because the independent HF Air gate still reads it.
- On stereo-link topology changes, follower state is seeded across linked/unlinked representations to avoid a control discontinuity. The channel followers receive one transition update before switching into linked mode.
- **Character Stage 2 ADAA:** factor the cubic residual as `(x + x_prev) * (0.25 * (x2 + x2_prev) - 0.375 * (mean_square + mean_square_prev))`. This is algebraically equivalent to the previous `aa3 - 1.5 * ms * mid` expression, with fewer intermediate multiplies. Floating-point rounding order changes slightly; listening/null validation is required.
- No Character/HF filter coefficients, detector time constants, voicing gains, HF A/B levels, Air gate, spatial processing, RTP, ring buffers, output scheduling, or drift handling were intentionally changed.
- Per-stage cycle profiling remains available when `CONFIG_DSP_CHARACTER_PROFILE=y` (Kconfig default is `y`). The endpoint `GET /api/dsp/character_diag` reports `stage_avg_us=[Stage1, Stage2, HF]` and matching `stage_max_us`. These figures isolate DSP sections more usefully than task CPU percentages.
- Build, runtime cycle measurements, underrun validation and listening A/B on the ESP32-S3 remain mandatory; source-level operation reduction is not a measured millisecond claim.


### HF arithmetic reduction follow-up

- HF A-band squared output is now computed once per channel/sample when either Air H2 or spectral-flux metering needs it. The same cached power feeds both paths, avoiding a second identical multiplication when both features are active.
- HF transient A/B and sibling-guard ratios now multiply by a two-iteration Newton–Raphson reciprocal approximation rather than invoking float division per sample. All denominators have positive offsets (0.0012, 0.0015, or 0.0005), so the helper's input is positive and normal for the audio signal range.
- An offline float32 sweep over denominator values from 0.0005 to 100 found maximum reciprocal relative error around 6.7e-6 after two iterations. This is a numerical estimate, not an ESP32-S3 cycle benchmark; device listening and cycle measurements remain required.
- The changes affect only HF control arithmetic. Bandpass coefficients, detector attack/release, thresholds, soft-decision curve, A/B gains, Air H2 amount and output mix remain unchanged apart from negligible reciprocal approximation rounding.

## 14. HF inner-loop performance pass 2

- HF smoothstep shaping now uses a bounded branch-free helper. Every A/B/guard input is clamped to [0, 1] immediately before shaping, so the helper no longer repeats two range-check branches per call; the transfer curve is unchanged.
- The shared per-frame A/B mix and spectral-flux gains are calculated once and reused for left/right output, rather than repeating those common multiplications in both channel paths.
- No HF filter coefficients, detector/envelope state, attack/release constants, transient thresholds, soft-decision curve, sibling guard, Air H2 path, or programmed A/B strength were intentionally changed. Gain factorization may change only last-bit float rounding.
- This is a source-level operation reduction, not a measured timing result. Build on ESP-IDF, compare `character_diag` and `dsp_avg` on the same track/configuration, then level-match and listen for transient/sibilance/image changes before keeping the pass.


## 15. V8.1 — baseline implementation

This section records the V8.1 baseline. Its P1/P2/P3 factory-default policy is superseded by V8.2 in section 16; its ADAA and Character-path notes remain applicable.

### Decisions from the 2026-12-06 offline review

- At the V8.1 baseline, **P1/P2/P3 factory defaults were OFF** for both Tube and British. V8.2 changes only the profile-managed defaults and adds a versioned migration; see section 16.
- P3 Meter remains OFF unless explicitly enabled for measurement. The controller must show meaningful intervention on real music and pass listening A/B before it earns default CPU time.
- The Character generated-residual filter is now an **80 Hz LR4 high-pass**, implemented as two cascaded 2nd-order sections with Q=0.7071. This gives approximately 12.4 dB attenuation at the simulated 60 Hz difference product and about 0.34 dB at 180 Hz, matching the user's host simulation. It does not filter the original dry bass.
- The Character nonlinear core defaults to the direct polynomial residual path. The direct path receives a provisional +4.5% harmonic-coefficient compensation based on offline simulation. First-order ADAA remains available through `CONFIG_DSP_CHARACTER_USE_ADAA=y` for device A/B; it is not the default.
- Neither the residual LR4 HPF nor direct-polynomial voicing has yet passed ESP32-S3 listening or cycle validation.

### ABL-lite integration

- Integrated the supplied module under `components/abl_lite`.
- It processes interleaved float output **after AirPlay volume/fade and before the existing stereo soft limiter and PCM24 quantizer**, so its threshold is referenced to the I2S output level.
- It uses an LR4 low/high split, stereo-linked bass peak detection, approximately 2 ms look-ahead, and gain control on the low branch only. The existing XSMT GPIO12 sequence is unchanged.
- `CONFIG_ABL_LITE_ENABLE` defaults to **n**. When disabled, the original I2S conversion loop is compiled unchanged and no ABL float scratch buffer is allocated. Enabling it adds about 2 ms latency.
- The optional full-band RMS limiter remains disabled by default (`CONFIG_ABL_LITE_RMS_LIMIT_DBFS=0`). Do not enable it as part of bass protection without a separate thermal/long-term level requirement.
- The imported patch's box-average smoothing of the sliding minimum was removed. Averaging can raise gain above the required value for the delayed sample, contradicting the claimed no-overshoot guarantee. The implementation applies the sliding minimum directly on attack and uses bounded release toward that minimum.
- Config hand-off uses atomic payload fields and a serialized writer, avoiding the non-atomic struct data race in the original seqlock draft.

### ABL-lite calibration and safety

- Keep ABL-lite disabled until calibrated on the actual amplifier/subwoofer/crossover chain.
- Use a short 50 Hz sine test at a controlled level and stop immediately at first audible distortion or abnormal driver excursion. Set the threshold below the observed onset with headroom. Do not treat nominal RAOP volume conversion alone as the DAC-level measurement because DSP master/PEQ gain also affects the signal reaching I2S.
- The nominal RAOP mapping in `raop.c` is `dB = 30 * (v - 1)` for normalized volume `v`. With the same DSP preset and signal path used for calibration, account for additional DSP gain before translating that point into an I2S dBFS threshold.
- ABL-lite is a signal limiter, not a physical excursion/thermal model. Select split frequency with the confirmed analog crossover in mind.

### Validation status

- Source integration only. No ESP-IDF build, firmware flash, on-device CPU measurement, or listening A/B has been performed for V8.1 by this change.
- Before enabling ABL-lite, run host tests in `components/abl_lite/test_abl_lite.c` using the documented GCC command, then build with ESP-IDF and verify no XSMT startup/pop, underrun, click, or output-level regression.
- Compare Character direct polynomial against ADAA using the same input, volume, preset, and level-matched listening. Measure `character_diag`, `dsp_avg`, `dsp_max`, and output underruns.
- Verify the 80 Hz residual LR4 HPF using bass intermodulation tests and listening for loss of bass body. Do not combine this evaluation with the ADAA A/B.
- `components/esp-raop-receiver/src/audio_buffer.c` remains untouched from the V8 parent; RTP prebuffer, ring-buffer, drift, and output scheduling behavior are outside this change.


## 16. V8.2 — Adaptive Harmonic Control response correction

### Root causes found in the V8.1 sample path

- **P1 sensitivity collapsed at normal listening levels.** The old transient detector multiplied an absolute envelope difference by 4.0. The same transient at a lower signal level therefore produced proportionally less control, even though its relative attack shape was unchanged.
- **P2 sensitivity collapsed with programme level.** The old controller used the absolute difference between fixed-scale band-energy values. When the listener reduced volume, both values and their difference shrank, so P2 became nearly inactive.
- **P3 was not proven ineffective or effective.** Its controller is a true generated-residual RMS ceiling, so it correctly does nothing below its budget. The current 18–40% UI budgets must not be retuned without the device's measured pre-budget harmonic-to-dry baseline.

### P1 correction

- Reuses the existing 1.5 ms fast / 12 ms slow envelope followers.
- The attack excess is now normalized by the current fast envelope using the existing bounded positive reciprocal helper:
  `max(fast - 1.25 * slow - 0.0006, 0) / (fast + 0.0012)`.
- This removes the previous absolute-level dependency and aligns the detector's scale with the proven HF transient detector approach.
- Existing P1 H2/H3 reduction ceilings (10% / 25% at full strength and full transient activity) are retained. No new stage, filter, allocation, FFT, or per-sample division is added.

### P2 correction

- Computes relative cross-band dominance as `abs(upper - lower) / (upper + lower + 0.02)` using the same bounded reciprocal helper.
- Uses stereo-averaged band energies and one shared allocation for L/R, avoiding independent P2 gain movement between channels.
- The 0.02 activity floor suppresses decisions close to silence while preventing ordinary low-volume programme material from collapsing P2 sensitivity.
- Retains the two existing source bands and their overlap. The maximum allocation coefficients are raised moderately: Stage 1 H2 16%, Stage 2 H2 12%, Stage 2 H3 30% at full strength and full dominance. The existing combined H2/H3 safety clamps (20% / 30%) remain authoritative.
- P2 is still an allocation controller, not an EQ or a new harmonic generator.

### New runtime diagnostics

`GET /api/dsp/character_v8` now additionally reports latest-block values:

- `p1_activity_pct`: mean normalized P1 transient activity.
- `p2_activity_pct`: mean normalized P2 cross-band dominance.
- `p12_h2_reduction_pct` / `p12_h3_reduction_pct`: actual combined P1+P2 gain reductions after the shared safety clamps.
- `p3_applied_reduction_pct`: current linked P3 harmonic-only gain reduction.

These values are runtime diagnostics only; they are not stored in NVS. P1/P2 statistics are calculated only when the corresponding control is active, accumulated locally, and published once per audio block. They do not add per-sample atomics or logging.

### Preset and validation policy

- **Tube profile:** P1 ON at 40%, P2 ON at 40%, P3 OFF. **British profile:** P1 ON at 60%, P2 ON at 60%, P3 OFF. Custom profile defaults all three controls OFF. The P3 threshold and maximum-reduction values remain stored as profile starting values, but the controller is not enabled until its baseline is measured.
- Profile selection applies these settings immediately at runtime. Manual P1/P2/P3 edits move Character to Custom; **Save preset** persists the resulting AHC values in the selected preset's companion NVS blob. Preset switching and reboot restore that saved state.
- The companion `v8_<preset>` blob keeps the same field layout but advances from version 1 to version 2. On load, only exact legacy Tube/British factory tuples (V8.0 all-ON or V8.1 all-OFF) migrate to the V8.2 profile defaults. Other version-1 A/B values are preserved and rewritten as version 2.
- The API reports detector activity and actual combined P1/P2 H2/H3 reductions after shared safety clamps. The /dsp page polls and displays those metrics while any AHC controller is active. P3 Meter remains independently switchable and diagnostic only.
- P3's budget mapping remains untouched pending real-device meter capture.
- Required device validation: build/flash; compare P1-only, P2-only and P1+P2 at matched programme level; inspect activity/reduction metrics; confirm no audible thinning, transient dulling, image movement or underrun regression. Capture P3 meter baseline separately before enabling or retuning its controller.
- Source-level changes are committed, but no ESP-IDF build, device cycle benchmark, firmware flash or listening A/B has yet been run for this V8.2 update. Do not treat source completion as hardware/audio validation.

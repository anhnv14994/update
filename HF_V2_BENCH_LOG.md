# V7.1 ESP32-S3 HF V2 bench log

Copy one block per configuration from V7.1.md. Do not compare runs made with different tracks, gain, preset, or Character Stage 1/2 state.

| Item | Value |
|---|---|
| Firmware commit | |
| ESP-IDF version / target | |
| CPU MHz / PSRAM mode | |
| Sample rate / block size | |
| Preset / master / AirPlay volume | |
| Test file + exact time range | |
| Character Stage 1 / Stage 2 | |
| HF A / strength | |
| HF B / strength | |
| Soft Decision / Stereo Link / Block Flux | |
| Air H2 | |
| Stage 1 avg / max (µs) | |
| Stage 2 avg / max (µs) | |
| HF total avg / max (µs) | |
| Character total avg / block (µs) | |
| dsp_avg / dsp_max | |
| underruns / overruns / DMA lead | |
| Audible crackle / sibilance / image shift | |
| Listening result (level-matched) | |
| Keep / reject / repeat | |

## Required captures

- Browser screenshot of /dsp showing all HF V2 switch states and Character timing.
- Serial log covering each run, including playback-health counters.
- Same audio excerpt and exact V7.1 commit SHA in every report.
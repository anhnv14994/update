#!/usr/bin/env python3
"""Generate a state-aware ECC83 common-cathode current LUT.

Run from the repository root:
    python3 tools/generate_analog_model_tables.py

The host-side generator solves the Koren plate-current model and loaded
incremental plate load-line. Firmware performs only bilinear LUT lookup and
explicit RC state updates at 2x internal sample rate.
"""
from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "components/dsp_engine/analog_device_model_tables.h"

FS = 44_100.0
OVERSAMPLE = 2.0
MU = 100.0
EX = 1.4
KG1 = 1060.0
KP = 600.0
KVB = 300.0

# Philips ECC83 AF-amplifier reference, 350 V / 220 kOhm / 1.5 kOhm row.
B_PLUS_V = 350.0
PLATE_RESISTOR_OHM = 220_000.0
CATHODE_RESISTOR_OHM = 1_500.0
GRID_LEAK_OHM = 1_000_000.0
INPUT_COUPLING_F = 10.0e-9
OUTPUT_COUPLING_F = 10.0e-9
CATHODE_BYPASS_F = 50.0e-6
NEXT_STAGE_LOAD_OHM = 680_000.0
SOURCE_IMPEDANCE_OHM = 100.0  # Low-impedance DAC/line-source interface assumption.

INPUT_VOLTS_PER_FULL_SCALE = 0.25
GRID_MIN_V = -0.55
GRID_MAX_V = 0.55
GRID_POINTS = 129
CATHODE_MIN_V = 0.60
CATHODE_MAX_V = 3.00
CATHODE_POINTS = 65
BISECTION_STEPS = 72
SLOPE_DELTA_V = 1.0e-4


def softplus(value: float) -> float:
    if value > 50.0:
        return value
    if value < -50.0:
        return math.exp(value)
    return math.log1p(math.exp(value))


def plate_current(vpk: float, vgk: float) -> float:
    if vpk <= 0.0:
        return 0.0
    e1 = (vpk / KP) * softplus(
        KP * (1.0 / MU + vgk / math.sqrt(KVB + vpk * vpk))
    )
    return 2.0 * max(e1, 0.0) ** EX / KG1


def bisect(fn, low: float, high: float) -> float:
    f_low = fn(low)
    f_high = fn(high)
    if f_low >= 0.0:
        return low
    if f_high <= 0.0:
        return high
    for _ in range(BISECTION_STEPS):
        mid = 0.5 * (low + high)
        if fn(mid) > 0.0:
            high = mid
        else:
            low = mid
    return 0.5 * (low + high)


def c_float(value: float) -> str:
    text = f"{value:.10g}"
    if "." not in text and "e" not in text:
        text += ".0"
    return text + "f"


def parallel(a: float, b: float) -> float:
    return 1.0 / (1.0 / a + 1.0 / b)


def solve_operating_point() -> tuple[float, float, float, float]:
    def residual(current: float) -> float:
        vk = current * CATHODE_RESISTOR_OHM
        va = B_PLUS_V - current * PLATE_RESISTOR_OHM
        return current - plate_current(va - vk, -vk)

    iq = bisect(
        residual, 0.0,
        B_PLUS_V / (PLATE_RESISTOR_OHM + CATHODE_RESISTOR_OHM)
    )
    vkq = iq * CATHODE_RESISTOR_OHM
    vaq = B_PLUS_V - iq * PLATE_RESISTOR_OHM
    return iq, vkq, vaq, vaq - vkq


def main() -> None:
    iq, vkq, vaq, vpkq = solve_operating_point()
    ac_plate_load = parallel(PLATE_RESISTOR_OHM, NEXT_STAGE_LOAD_OHM)

    def solve_current(grid_v: float, cathode_v: float) -> float:
        def residual(current: float) -> float:
            vpk = (
                vpkq
                - (current - iq) * ac_plate_load
                - (cathode_v - vkq)
            )
            vgk = grid_v - cathode_v
            return current - plate_current(vpk, vgk)

        return bisect(residual, 0.0, 0.008)

    gm = (
        solve_current(SLOPE_DELTA_V, vkq)
        - solve_current(-SLOPE_DELTA_V, vkq)
    ) / (2.0 * SLOPE_DELTA_V)

    gp_delta_v = 0.1
    gp = (
        plate_current(vpkq + gp_delta_v, -vkq)
        - plate_current(vpkq - gp_delta_v, -vkq)
    ) / (2.0 * gp_delta_v)
    rp = 1.0 / gp
    output_resistance = parallel(PLATE_RESISTOR_OHM, rp)

    input_tau = (SOURCE_IMPEDANCE_OHM + GRID_LEAK_OHM) * INPUT_COUPLING_F
    output_tau = (output_resistance + NEXT_STAGE_LOAD_OHM) * OUTPUT_COUPLING_F
    cathode_tau = CATHODE_RESISTOR_OHM * CATHODE_BYPASS_F

    alpha_input = math.exp(-1.0 / (FS * OVERSAMPLE * input_tau))
    alpha_output = math.exp(-1.0 / (FS * OVERSAMPLE * output_tau))
    alpha_cathode = math.exp(-1.0 / (FS * OVERSAMPLE * cathode_tau))

    grid_axis = [
        GRID_MIN_V + i * (GRID_MAX_V - GRID_MIN_V) / (GRID_POINTS - 1)
        for i in range(GRID_POINTS)
    ]
    cathode_axis = [
        CATHODE_MIN_V + i * (CATHODE_MAX_V - CATHODE_MIN_V) / (CATHODE_POINTS - 1)
        for i in range(CATHODE_POINTS)
    ]

    table: list[float] = []
    previous_row: list[float] | None = None
    for cathode_v in cathode_axis:
        row = [solve_current(grid_v, cathode_v) for grid_v in grid_axis]
        if any(not math.isfinite(value) for value in row):
            raise RuntimeError("non-finite ECC83 current table entry")
        if any(row[i] < row[i - 1] for i in range(1, len(row))):
            raise RuntimeError("ECC83 current is not monotonic with grid voltage")
        if previous_row is not None and any(
            row[i] > previous_row[i] for i in range(GRID_POINTS)
        ):
            raise RuntimeError("ECC83 current is not monotonic with cathode voltage")
        table.extend(row)
        previous_row = row

    # The grid remains at or below cathode potential over the complete table.
    if GRID_MAX_V >= CATHODE_MIN_V:
        raise RuntimeError("grid-current region would enter the static table")

    values = {
        "TRIODE_IQ_A": iq,
        "TRIODE_VKQ_V": vkq,
        "TRIODE_CATHODE_RESISTOR_OHM": CATHODE_RESISTOR_OHM,
        "TRIODE_INPUT_COUPLING_F": INPUT_COUPLING_F,
        "TRIODE_OUTPUT_COUPLING_F": OUTPUT_COUPLING_F,
        "TRIODE_CATHODE_BYPASS_F": CATHODE_BYPASS_F,
        "TRIODE_GRID_LEAK_OHM": GRID_LEAK_OHM,
        "TRIODE_NEXT_STAGE_LOAD_OHM": NEXT_STAGE_LOAD_OHM,
        "TRIODE_SOURCE_IMPEDANCE_OHM": SOURCE_IMPEDANCE_OHM,
        "TRIODE_VAQ_V": vaq,
        "TRIODE_VPKQ_V": vpkq,
        "TRIODE_GM_A_PER_V": gm,
        "TRIODE_INPUT_VOLTS_PER_FS": INPUT_VOLTS_PER_FULL_SCALE,
        "TRIODE_INPUT_HPF_ALPHA_2X": alpha_input,
        "TRIODE_OUTPUT_HPF_ALPHA_2X": alpha_output,
        "TRIODE_CATHODE_LPF_ALPHA_2X": alpha_cathode,
        "TRIODE_OUTPUT_RESISTANCE_OHM": output_resistance,
        "TRIODE_AC_PLATE_LOAD_OHM": ac_plate_load,
    }

    header = [
        "/* Generated by tools/generate_analog_model_tables.py. */",
        "/* ECC83 Koren + Philips reference-stage load line + cathode state. */",
        "#pragma once",
        "",
        f"#define TRIODE_OVERSAMPLE {int(OVERSAMPLE)}U",
        f"#define TRIODE_GRID_POINTS {GRID_POINTS}U",
        f"#define TRIODE_CATHODE_POINTS {CATHODE_POINTS}U",
        f"#define TRIODE_GRID_MIN_V ({c_float(GRID_MIN_V)})",
        f"#define TRIODE_GRID_MAX_V ({c_float(GRID_MAX_V)})",
        f"#define TRIODE_CATHODE_MIN_V ({c_float(CATHODE_MIN_V)})",
        f"#define TRIODE_CATHODE_MAX_V ({c_float(CATHODE_MAX_V)})",
        f"#define TRIODE_GRID_SCALE ({c_float((GRID_POINTS - 1) / (GRID_MAX_V - GRID_MIN_V))})",
        f"#define TRIODE_CATHODE_SCALE ({c_float((CATHODE_POINTS - 1) / (CATHODE_MAX_V - CATHODE_MIN_V))})",
    ]
    for name, value in values.items():
        header.append(f"#define {name} ({c_float(value)})")
    header.extend([
        "",
        "static const float s_triode_current_lut[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS] = {",
    ])
    for row in range(CATHODE_POINTS):
        start = row * GRID_POINTS
        vals = table[start:start + GRID_POINTS]
        header.append("    {")
        for offset in range(0, GRID_POINTS, 6):
            chunk = ", ".join(f"{v:.9e}f" for v in vals[offset:offset + 6])
            suffix = "," if offset + 6 < GRID_POINTS else ""
            header.append(f"        {chunk}{suffix}")
        header.append("    }" + ("," if row + 1 < CATHODE_POINTS else ""))
    header.append("};")
    header.append("")
    OUTPUT.write_text("\n".join(header), encoding="utf-8")

    print(f"Generated {OUTPUT} ({len(table)} current samples)")
    print(
        f"ECC83 Q: Ia={iq * 1e3:.6f} mA, "
        f"Va={vaq:.3f} V, Vk={vkq:.3f} V, VAK={vpkq:.3f} V"
    )
    print(
        f"gm(load)={gm * 1e3:.6f} mA/V, rp={rp / 1e3:.3f} kOhm, "
        f"Rout={output_resistance / 1e3:.3f} kOhm"
    )
    print(
        f"RC corners: input={1.0 / (2.0 * math.pi * input_tau):.2f} Hz, "
        f"output={1.0 / (2.0 * math.pi * output_tau):.2f} Hz, "
        f"cathode open-loop={1.0 / (2.0 * math.pi * cathode_tau):.2f} Hz"
    )
    print(
        f"2x alphas: input={alpha_input:.9f}, "
        f"output={alpha_output:.9f}, cathode={alpha_cathode:.9f}"
    )


if __name__ == "__main__":
    main()

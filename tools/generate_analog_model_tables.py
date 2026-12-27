#!/usr/bin/env python3
"""Generate ECC83 current and residual-antiderivative LUTs.

Run from the repository root:
    python3 tools/generate_analog_model_tables.py

The host-side generator solves the Koren plate-current model and loaded
incremental plate load-line. Firmware uses bilinear LUT lookup, quasi-static
residual ADAA and explicit input/output/cathode RC state updates.
"""
from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "components/dsp_engine/analog_device_model_tables.h"

FS = 44_100.0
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
# Absolute grid-node voltage, including positive-grid conduction.
GRID_MIN_V = -1.50
GRID_MAX_V = 1.70
GRID_POINTS = 129
CATHODE_MIN_V = 0.60
CATHODE_MAX_V = 3.00
CATHODE_POINTS = 65
BISECTION_STEPS = 72
SLOPE_DELTA_V = 1.0e-4
ADAA_EPSILON_V = 1.0e-6

# DAFx-11 measured 12AX7 RSD-1 grid-current fit (representative tube data).
GRID_G = 6.177e-4
GRID_C = 9.901
GRID_XI = 1.314
GRID_I0_A = 8.025e-8


def c_float(value: float) -> str:
    text = f"{value:.10g}"
    if "." not in text and "e" not in text:
        text += ".0"
    return text + "f"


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


def grid_current(vgk: float) -> float:
    softplus_v = softplus(GRID_C * vgk) / GRID_C
    return GRID_G * softplus_v ** GRID_XI + GRID_I0_A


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


def emit_table(name: str, values: list[float]) -> list[str]:
    lines = [
        f"static const float {name}[TRIODE_CATHODE_POINTS][TRIODE_GRID_POINTS] = {{"
    ]
    for row in range(CATHODE_POINTS):
        start = row * GRID_POINTS
        row_values = values[start:start + GRID_POINTS]
        lines.append("    {")
        for offset in range(0, GRID_POINTS, 6):
            chunk = ", ".join(
                f"{value:.9e}f" for value in row_values[offset:offset + 6]
            )
            suffix = "," if offset + 6 < GRID_POINTS else ""
            lines.append(f"        {chunk}{suffix}")
        lines.append("    }" + ("," if row + 1 < CATHODE_POINTS else ""))
    lines.append("};")
    return lines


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
    if not math.isfinite(gm) or gm <= 0.0:
        raise RuntimeError("invalid ECC83 loaded small-signal transconductance")

    gp_delta_v = 0.1
    gp = (
        plate_current(vpkq + gp_delta_v, -vkq)
        - plate_current(vpkq - gp_delta_v, -vkq)
    ) / (2.0 * gp_delta_v)
    if not math.isfinite(gp) or gp <= 0.0:
        raise RuntimeError("invalid ECC83 plate conductance")

    rp = 1.0 / gp
    output_resistance = parallel(PLATE_RESISTOR_OHM, rp)

    input_tau = (
        SOURCE_IMPEDANCE_OHM + GRID_LEAK_OHM
    ) * INPUT_COUPLING_F
    output_tau = (
        output_resistance + NEXT_STAGE_LOAD_OHM
    ) * OUTPUT_COUPLING_F
    cathode_tau = CATHODE_RESISTOR_OHM * CATHODE_BYPASS_F

    alpha_input = math.exp(-1.0 / (FS * input_tau))
    alpha_output = math.exp(-1.0 / (FS * output_tau))
    alpha_cathode = math.exp(-1.0 / (FS * cathode_tau))

    grid_axis = [
        GRID_MIN_V + i * (GRID_MAX_V - GRID_MIN_V) / (GRID_POINTS - 1)
        for i in range(GRID_POINTS)
    ]
    cathode_axis = [
        CATHODE_MIN_V + i * (CATHODE_MAX_V - CATHODE_MIN_V) / (CATHODE_POINTS - 1)
        for i in range(CATHODE_POINTS)
    ]

    current_table: list[float] = []
    grid_current_table: list[float] = []
    antiderivative_table: list[float] = []
    previous_row: list[float] | None = None
    previous_grid_row: list[float] | None = None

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

        grid_row = [
            grid_current(grid_v - cathode_v) for grid_v in grid_axis
        ]
        if any(not math.isfinite(value) for value in grid_row):
            raise RuntimeError("non-finite ECC83 grid-current table entry")
        if any(grid_row[i] < grid_row[i - 1] for i in range(1, GRID_POINTS)):
            raise RuntimeError("ECC83 grid current is not monotonic with grid voltage")
        if previous_grid_row is not None and any(
            grid_row[i] > previous_grid_row[i] for i in range(GRID_POINTS)
        ):
            raise RuntimeError("ECC83 grid current is not monotonic with cathode voltage")

        transfer = [
            (current - iq) / (gm * INPUT_VOLTS_PER_FULL_SCALE)
            for current in row
        ]
        normalized_input = [
            grid_v / INPUT_VOLTS_PER_FULL_SCALE for grid_v in grid_axis
        ]
        residual = [
            transfer[i] - normalized_input[i] for i in range(GRID_POINTS)
        ]

        antiderivative = [0.0]
        for i in range(1, GRID_POINTS):
            area = 0.5 * (grid_axis[i] - grid_axis[i - 1]) * (
                residual[i] + residual[i - 1]
            )
            antiderivative.append(antiderivative[-1] + area)

        if any(not math.isfinite(value) for value in antiderivative):
            raise RuntimeError("non-finite ECC83 antiderivative table entry")

        current_table.extend(row)
        grid_current_table.extend(grid_row)
        antiderivative_table.extend(antiderivative)
        previous_row = row
        previous_grid_row = grid_row

    if not (GRID_MIN_V < CATHODE_MIN_V < GRID_MAX_V):
        raise RuntimeError("grid-current table does not span negative and positive Vgk")
    if not (CATHODE_MIN_V < vkq < CATHODE_MAX_V):
        raise RuntimeError("ECC83 quiescent cathode point outside LUT")
    # Philips table: 350 V / 220 kOhm / 1.5 kOhm / 680 kOhm reports 0.85 mA.
    if abs(iq - 0.85e-3) / 0.85e-3 > 0.10:
        raise RuntimeError("Koren quiescent current no longer matches Philips reference")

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
        "TRIODE_ADAA_EPSILON_V": ADAA_EPSILON_V,
        "TRIODE_GRID_CURRENT_G_A_PER_V_XI": GRID_G,
        "TRIODE_GRID_CURRENT_C": GRID_C,
        "TRIODE_GRID_CURRENT_XI": GRID_XI,
        "TRIODE_GRID_CURRENT_I0_A": GRID_I0_A,
        "TRIODE_GRID_CHARGE_GAIN_V_PER_A": 1.0 / (FS * INPUT_COUPLING_F),
        "TRIODE_INPUT_HPF_ALPHA": alpha_input,
        "TRIODE_OUTPUT_HPF_ALPHA": alpha_output,
        "TRIODE_CATHODE_LPF_ALPHA": alpha_cathode,
        "TRIODE_OUTPUT_RESISTANCE_OHM": output_resistance,
        "TRIODE_AC_PLATE_LOAD_OHM": ac_plate_load,
    }

    header = [
        "/* Generated by tools/generate_analog_model_tables.py. */",
        "/* ECC83 Koren/Philips stage + DAFx-11 measured 12AX7 grid-current fit. */",
        "#pragma once",
        "",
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

    header.extend(emit_table("s_triode_current_lut", current_table))
    header.extend(emit_table("s_triode_grid_current_lut", grid_current_table))
    header.extend(emit_table("s_triode_antiderivative_lut", antiderivative_table))
    header.append("")
    OUTPUT.write_text("\n".join(header), encoding="utf-8")

    print(
        f"Generated {OUTPUT} ({len(current_table)} plate-current, "
        f"{len(grid_current_table)} grid-current and "
        f"{len(antiderivative_table)} antiderivative samples)"
    )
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
        f"44.1 kHz alphas: input={alpha_input:.9f}, "
        f"output={alpha_output:.9f}, cathode={alpha_cathode:.9f}"
    )
    print(
        "12AX7 grid-current fit: "
        f"Ig(Vgk=0.5V)={grid_current(0.5) * 1e3:.3f} mA, "
        f"Ig(Vgk=1.0V)={grid_current(1.0) * 1e3:.3f} mA"
    )


if __name__ == "__main__":
    main()

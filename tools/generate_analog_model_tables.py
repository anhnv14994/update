#!/usr/bin/env python3
"""Generate the V9.1 circuit-derived analog-model LUTs.

Run from the repository root:
    python3 tools/generate_analog_model_tables.py

Only the host-side generator solves the nonlinear device/load-line equations.
The firmware consumes the generated 4097-node transfer and antiderivative LUTs.
"""
from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "components/dsp_engine/analog_device_model_tables.h"
POINTS = 4097
X_MIN = -2.0
X_MAX = 2.0
DX = (X_MAX - X_MIN) / (POINTS - 1)
BISECTION_STEPS = 80
SLOPE_DELTA_V = 1.0e-4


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


# ECC83 / 12AX7 Koren reference values.
TRIODE = {
    "mu": 100.0, "ex": 1.4, "kg1": 1060.0,
    "kp": 600.0, "kvb": 300.0,
    "bplus": 350.0, "ra": 150_000.0, "rk": 1_500.0,
    "volts_per_full_scale": 0.90,
}


def softplus(value: float) -> float:
    if value > 50.0:
        return value
    if value < -50.0:
        return math.exp(value)
    return math.log1p(math.exp(value))


def triode_plate_current(vpk: float, vgk: float) -> float:
    if vpk <= 0.0:
        return 0.0
    p = TRIODE
    exponent = p["kp"] * (
        1.0 / p["mu"] + vgk / math.sqrt(p["kvb"] + vpk * vpk)
    )
    e1 = (vpk / p["kp"]) * softplus(exponent)
    return 2.0 * max(e1, 0.0) ** p["ex"] / p["kg1"]


def solve_triode_current(v_grid: float) -> float:
    p = TRIODE

    def residual(current: float) -> float:
        vpk = p["bplus"] - current * (p["ra"] + p["rk"])
        vgk = v_grid - current * p["rk"]
        return current - triode_plate_current(vpk, vgk)

    return bisect(residual, 0.0, p["bplus"] / (p["ra"] + p["rk"]))


# 2N5457 nominal reference. VP and lambda are provisional model anchors,
# not guaranteed values for every manufacturer's device/sample.
JFET = {
    "idss": 0.003, "vp": -3.06, "lambda": 0.015, "lambda_reference_vds": 15.0,
    "vdd": 15.0, "idq": 0.0015, "rd": 5_000.0,
    "volts_per_full_scale": 0.50,
}


def derive_source_resistor() -> float:
    p = JFET
    low, high = 0.0, 3_000.0
    for _ in range(BISECTION_STEPS):
        rs = 0.5 * (low + high)
        vgs = -p["idq"] * rs
        vds = p["vdd"] - p["idq"] * (p["rd"] + rs)
        current = (
            p["idss"] * (1.0 - vgs / p["vp"]) ** 2
            * (1.0 + p["lambda"] * vds) / (1.0 + p["lambda"] * p["lambda_reference_vds"])
        )
        if current > p["idq"]:
            low = rs
        else:
            high = rs
    return 0.5 * (low + high)


JFET["rs"] = derive_source_resistor()
JFET["beta"] = JFET["idss"] / (JFET["vp"] * JFET["vp"])


def jfet_drain_current(vgs: float, vds: float) -> float:
    p = JFET
    vov = vgs - p["vp"]
    if vds <= 0.0 or vov <= 0.0:
        return 0.0

    modulation = (
        (1.0 + p["lambda"] * vds)
        / (1.0 + p["lambda"] * p["lambda_reference_vds"])
    )
    if vds < vov:
        # Ohmic/linear region, continuous with the Shockley saturation law.
        return p["beta"] * modulation * vds * (2.0 * vov - vds)

    # Pinch-off/saturation region with channel-length modulation.
    return p["idss"] * (1.0 - vgs / p["vp"]) ** 2 * modulation


def solve_jfet_current(v_gate: float) -> float:
    p = JFET
    upper = p["vdd"] / (p["rd"] + p["rs"])

    def residual(current: float) -> float:
        # This is the real instantaneous source-resistor feedback equation.
        vgs = v_gate - current * p["rs"]
        vds = p["vdd"] - current * (p["rd"] + p["rs"])
        return current - jfet_drain_current(vgs, vds)

    return bisect(residual, 0.0, upper)


def make_transfer_table(solver, quiescent_current: float,
                        small_signal_gm: float, volts_per_full_scale: float):
    transfer = []
    for index in range(POINTS):
        x = X_MIN + index * DX
        current = solver(x * volts_per_full_scale)
        # The common-source/common-cathode inversion is corrected here:
        # rising device current creates a positive output signal.
        transfer.append(
            (current - quiescent_current)
            / (small_signal_gm * volts_per_full_scale)
        )

    # Integrate only G(x)=F(x)-x. The unity linear path stays direct,
    # avoiding the half-sample boxcar delay of applying ADAA to all of F.
    antiderivative = [0.0]
    for index in range(1, POINTS):
        x0 = X_MIN + (index - 1) * DX
        x1 = X_MIN + index * DX
        g0 = transfer[index - 1] - x0
        g1 = transfer[index] - x1
        area = 0.5 * DX * (g0 + g1)
        antiderivative.append(antiderivative[-1] + area)

    if not all(math.isfinite(value) for value in transfer + antiderivative):
        raise RuntimeError("non-finite circuit table")
    if any(transfer[i] < transfer[i - 1] - 1.0e-5
           for i in range(1, POINTS)):
        raise RuntimeError("non-monotonic transfer curve")
    center = POINTS // 2
    measured_gain = (
        transfer[center + 1] - transfer[center - 1]
    ) / (2.0 * DX)
    if abs(measured_gain - 1.0) > 0.02:
        raise RuntimeError(
            f"small-signal slope is not unity: {measured_gain:.6f}"
        )
    return transfer, antiderivative


def fmt(value: float) -> str:
    return f"{value:.8e}f"


def emit_array(name: str, values: list[float]) -> str:
    lines = [f"static const float {name}[ANALOG_MODEL_LUT_POINTS] = {{"]
    for offset in range(0, len(values), 6):
        chunk = ", ".join(fmt(v) for v in values[offset:offset + 6])
        suffix = "," if offset + 6 < len(values) else ""
        lines.append(f"    {chunk}{suffix}")
    lines.append("};")
    return "\n".join(lines) + "\n\n"


def main() -> None:
    triode_iq = solve_triode_current(0.0)
    triode_gm = (
        solve_triode_current(SLOPE_DELTA_V)
        - solve_triode_current(-SLOPE_DELTA_V)
    ) / (2.0 * SLOPE_DELTA_V)
    triode_va = TRIODE["bplus"] - triode_iq * TRIODE["ra"]
    triode_vk = triode_iq * TRIODE["rk"]
    triode_vak = triode_va - triode_vk

    jfet_iq = solve_jfet_current(0.0)
    jfet_gm = (
        solve_jfet_current(SLOPE_DELTA_V)
        - solve_jfet_current(-SLOPE_DELTA_V)
    ) / (2.0 * SLOPE_DELTA_V)
    jfet_vdq = JFET["vdd"] - jfet_iq * JFET["rd"]

    # Keep the gate junction reverse-biased across the full generated LUT.
    jfet_endpoint_current = solve_jfet_current(
        X_MAX * JFET["volts_per_full_scale"]
    )
    jfet_endpoint_vgs = (
        X_MAX * JFET["volts_per_full_scale"]
        - jfet_endpoint_current * JFET["rs"]
    )
    if jfet_endpoint_vgs > -0.10:
        raise RuntimeError(
            f"JFET LUT endpoint leaves reverse-bias region: VGS={jfet_endpoint_vgs:.3f} V"
        )

    triode_f, triode_a = make_transfer_table(
        solve_triode_current, triode_iq, triode_gm,
        TRIODE["volts_per_full_scale"]
    )
    jfet_f, jfet_a = make_transfer_table(
        solve_jfet_current, jfet_iq, jfet_gm,
        JFET["volts_per_full_scale"]
    )

    header = """/* Generated by tools/generate_analog_model_tables.py.
 * Do not hand-edit. Re-run the generator when circuit parameters change.
 * Uniform input grid: [-2, +2], 4097 nodes; F and antiderivative A of G=F-x.
 */
#pragma once

#define ANALOG_MODEL_LUT_POINTS 4097U
#define ANALOG_MODEL_LUT_MIN (-2.0f)
#define ANALOG_MODEL_LUT_MAX (2.0f)
#define ANALOG_MODEL_LUT_SCALE 1024.0f

"""
    header += emit_array("s_triode_f", triode_f)
    header += emit_array("s_triode_a", triode_a)
    header += emit_array("s_jfet_f", jfet_f)
    header += emit_array("s_jfet_a", jfet_a)
    OUTPUT.write_text(header, encoding="utf-8")

    print(f"Generated: {OUTPUT}")
    print(
        "ECC83: "
        f"IQ={triode_iq * 1e3:.6f} mA, "
        f"VA={triode_va:.3f} V, "
        f"VK={triode_vk:.3f} V, "
        f"VAK={triode_vak:.3f} V, "
        f"gm={triode_gm * 1e3:.6f} mA/V"
    )
    print(
        "2N5457 nominal: "
        f"IQ={jfet_iq * 1e3:.6f} mA, "
        f"VDQ={jfet_vdq:.3f} V, "
        f"RS={JFET['rs']:.3f} ohm, "
        f"VDSQ={JFET['vdd'] - jfet_iq * (JFET['rd'] + JFET['rs']):.3f} V, "
        f"gm={jfet_gm * 1e3:.6f} mA/V, "
        f"VGS at +LUT endpoint={jfet_endpoint_vgs:.3f} V"
    )
    print(
        "Grid: "
        f"{POINTS} points over [{X_MIN}, {X_MAX}], "
        f"dx={DX:.9f}"
    )


if __name__ == "__main__":
    main()

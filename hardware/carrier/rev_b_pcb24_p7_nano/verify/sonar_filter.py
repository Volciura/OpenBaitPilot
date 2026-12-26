"""P4 load budget and approximate hold-up. Replace assumptions with measurements."""
UBEC_LIMIT_A = 3.0
INPUT_V = 5.0
DIODE_DROP_V = 0.5
MIN_SONAR_V = 3.7
PEAK_A = 0.5
C8_F = 10e-6
C9_F = 100e-6


def estimate(supply_v, diode_v, wiring_drop_v, load_a, capacitance_f):
    sensor_v = supply_v - diode_v - wiring_drop_v
    margin_v = sensor_v - MIN_SONAR_V
    # Idealized constant current during a complete interruption. Ignores ESR, bias and leakage.
    hold_us = 1e6 * capacitance_f * max(margin_v, 0) / load_a
    return sensor_v, margin_v, hold_us


if __name__ == "__main__":
    print(f"Servo ceiling before reserve and charging current: {UBEC_LIMIT_A-PEAK_A:.2f} A")
    for v, vf, wiring, c in [(INPUT_V, DIODE_DROP_V, 0, C8_F + C9_F),
                              (4.75, 0.6, 0.15, 0.8 * C9_F)]:
        out, margin, us = estimate(v, vf, wiring, PEAK_A, c)
        print(f"J2 {v:.2f} V, diode {vf:.2f} V, harness {wiring:.2f} V, {c*1e6:.0f} uF, "
              f"load {PEAK_A:.2f} A -> {out:.2f} V, margin {margin:.2f} V, ideal hold {us:.0f} us")

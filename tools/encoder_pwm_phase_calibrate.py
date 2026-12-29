"""Calibrate a PWM electrical-angle reference against an already calibrated AB encoder.

Run from the repository root with the installed odrive Python package:
    python -m tools.encoder_pwm_phase_calibrate --serial SERIAL --output DIRECTORY
The procedure saves configuration and rotates the selected axis slowly in both directions.
"""

import argparse
import json
import math
import statistics
import time
from pathlib import Path


def wrap_error(value, period):
    return (value + period / 2) % period - period / 2


def fit_mapping(samples, counts, duty_min, duty_max):
    """Fit wrapped AB counts without treating a PWM wrap as a position jump."""
    if len(samples) < 200 or counts <= 0 or not 0 <= duty_min < duty_max <= 1:
        raise ValueError("Insufficient PWM data or invalid duty range")
    if not all(math.isfinite(count) and math.isfinite(duty) and 0 <= duty <= 1
               for count, duty in samples):
        raise ValueError("Non-finite or invalid PWM calibration samples")
    candidates = []
    for direction in (-1, 1):
        a = direction * counts / (duty_max - duty_min)
        angles = [2 * math.pi * ((count - a * duty) % counts) / counts
                  for count, duty in samples]
        b = math.atan2(sum(math.sin(x) for x in angles),
                       sum(math.cos(x) for x in angles)) * counts / (2 * math.pi)
        for _ in range(4):
            x = [duty for _, duty in samples]
            y = [count % counts + round((a * duty + b - count % counts) / counts) * counts
                 for count, duty in samples]
            xm, ym = statistics.mean(x), statistics.mean(y)
            denominator = sum((v - xm) ** 2 for v in x)
            if denominator < len(x) * 0.02:
                raise ValueError("PWM samples do not cover enough angles")
            a = sum((u - xm) * (v - ym) for u, v in zip(x, y)) / denominator
            b = ym - a * xm
        residuals = [wrap_error(count - a * duty - b, counts) for count, duty in samples]
        rms = math.sqrt(statistics.mean(v * v for v in residuals))
        candidates.append((rms, a, b, max(abs(v) for v in residuals)))
    rms, a, b, maximum = min(candidates)
    if not math.isfinite(a) or abs(a) < 1e-9:
        raise ValueError("PWM duty has no usable relationship to AB angle")
    span = counts / abs(a)
    low = (duty_min + duty_max - span) / 2
    high = low + span
    if not (0 <= low < high <= 1 and span > 0.5 and
            abs(span - (duty_max - duty_min)) < 0.01 and rms < 3 and maximum < 8):
        raise ValueError(f"PWM mapping is inconsistent: rms={rms:.3f}, max={maximum:.3f}, span={span:.6f}")
    return {"pwm_counts_per_period": counts, "pwm_duty_min": low,
            "pwm_duty_max": high, "pwm_direction": 1 if a > 0 else -1,
            "pwm_count_offset": (b + a * low) % counts,
            "rms_counts": rms, "max_error_counts": maximum, "samples": len(samples)}


def calibrate(serial, output, speed=0.05, duration=3.0, current=2.0, axis=0):
    if not __debug__:
        raise RuntimeError("Do not run motor calibration with Python optimisation enabled")
    import odrive
    from odrive import enums
    from tools.setup_hall_ab import verify_readback, wait_until
    from odrive.legacy_config import backup_config

    output.mkdir(parents=True, exist_ok=True)
    d = odrive.find_any(serial_number=serial, timeout=15)

    axis_name = "axis{}".format(axis)
    other_name = "axis{}".format(1 - axis)
    mode = getattr(enums, "ENCODER_MODE_ABZP", 4)
    expected = {}

    def idle():
        assert all(x.current_state == 1 and not x.motor.is_armed for x in (d.axis0, d.axis1))

    def power():
        assert d.config.dc_bus_undervoltage_trip_level < d.vbus_voltage < d.config.dc_bus_overvoltage_trip_level

    def errors():
        return [d.error, getattr(d, axis_name).error, getattr(d, axis_name).motor.error,
                getattr(d, axis_name).encoder.error, getattr(d, axis_name).controller.error]

    def save_reconnect():
        nonlocal d
        try:
            if not d.save_configuration():
                raise RuntimeError("save_configuration failed")
        except Exception as ex:
            if type(ex).__name__ not in ("ObjectLostError", "DeviceLostException"):
                raise
        time.sleep(1)
        d = odrive.find_any(serial_number=serial, timeout=15)
        deadline = time.monotonic() + 5
        while any(x.current_state != 1 for x in (d.axis0, d.axis1)) and time.monotonic() < deadline:
            assert not any(x.motor.is_armed for x in (d.axis0, d.axis1))
            time.sleep(0.05)
        wait_until(lambda: d.system_stats.uptime > 0, 5, "Firmware boot did not complete")
        idle()
        power()
        verify_readback(d, expected)

    idle()
    power()
    a, e = getattr(d, axis_name), getattr(d, axis_name).encoder
    assert not e.reboot_required, "Save configuration and reboot before calibration"
    pin = e.config.pwm_gpio_pin
    if pin in (1, 2):
        assert not d.config.enable_uart_a
    else:
        assert pin == 7 + axis
    assert e.config.mode == mode and e.config.use_index and e.config.use_index_offset
    assert a.motor.config.pre_calibrated and e.config.pre_calibrated
    assert a.motor.config.pole_pairs > 0 and e.config.cpr % a.motor.config.pole_pairs == 0
    assert not any(getattr(x.config, k) for x in (d.axis0, d.axis1) for k in
                   ("startup_closed_loop_control", "startup_encoder_index_search",
                    "startup_motor_calibration", "startup_encoder_offset_calibration"))
    assert math.isfinite(speed) and 0 < speed <= 0.1
    assert math.isfinite(duration) and 2 <= duration <= 10
    assert math.isfinite(current) and 0 < current <= min(2, a.motor.config.current_lim)
    assert 0 <= axis <= 1
    other = getattr(d, other_name)
    for component, fields in (("encoder.config", ("mode", "cpr", "pre_calibrated", "phase_offset", "phase_offset_float", "pwm_gpio_pin", "pwm_phase_calibrated", "pwm_count_offset")),
                              ("motor.config", ("pre_calibrated", "pole_pairs"))):
        obj = other
        for part in component.split("."): obj = getattr(obj, part)
        for field in fields: expected[f"{other_name}.{component}.{field}"] = getattr(obj, field)
    expected[f"{axis_name}.encoder.config.mode"] = mode
    expected[f"{axis_name}.encoder.config.pwm_gpio_pin"] = e.config.pwm_gpio_pin
    expected[f"{axis_name}.encoder.config.pwm_phase_calibrated"] = False
    for component, fields in (("encoder.config", ("cpr", "pre_calibrated", "phase_offset", "phase_offset_float", "direction", "index_offset", "use_index_offset")),
                              ("motor.config", ("pre_calibrated", "pole_pairs"))):
        obj = a
        for part in component.split("."): obj = getattr(obj, part)
        for field in fields: expected[f"{axis_name}.{component}.{field}"] = getattr(obj, field)
    before = backup_config(d)
    (output / "before-pwm-config.json").write_text(json.dumps(before, indent=2))
    e.config.pwm_counts_per_period = e.config.cpr // a.motor.config.pole_pairs
    e.config.pwm_phase_calibrated = False
    expected[f"{axis_name}.encoder.config.pwm_counts_per_period"] = e.config.pwm_counts_per_period
    save_reconnect()
    d.clear_errors()
    a, e = getattr(d, axis_name), getattr(d, axis_name).encoder
    limit = a.motor.config.current_lim
    original = {"watchdog": a.config.enable_watchdog, "timeout": a.config.watchdog_timeout,
                "control_mode": a.controller.config.control_mode,
                "input_mode": a.controller.config.input_mode,
                "lockin_current": a.config.calibration_lockin.current}
    samples, trace = [], []
    last_sequence = -1
    start = time.monotonic()

    def tick(label, collect=False):
        nonlocal last_sequence
        a.watchdog_feed()
        fault = errors()
        if any(fault):
            raise RuntimeError(f"Device fault during {label}: {fault}")
        trace.append({"t": time.monotonic() - start, "label": label,
                      "count": e.shadow_count, "velocity": e.vel_estimate})
        if collect:
            sequence, duty, count, valid = e.get_pwm_sample()
            if sequence != last_sequence and valid:
                samples.append((count, duty))
                last_sequence = sequence

    try:
        a.config.watchdog_timeout = 2
        a.watchdog_feed()
        a.config.enable_watchdog = True
        a.config.calibration_lockin.current = current
        a.requested_state = 6
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            tick("index")
            if e.index_found and e.is_ready and a.current_state == 1:
                break
            time.sleep(0.01)
        assert e.index_found and e.is_ready and a.current_state == 1
        time.sleep(0.1) # Discard the frame spanning the index counter reset.
        a.motor.config.current_lim = current
        a.controller.config.control_mode = 2
        a.controller.config.input_mode = 2
        a.controller.input_vel = 0
        a.requested_state = 8
        def closed_loop_started():
            tick("closed-loop-start")
            return a.current_state == 8 and a.motor.is_armed
        wait_until(closed_loop_started, 3, "Closed loop did not start")
        for label, target, seconds in (("hold", 0, 0.4), ("forward", speed, duration),
                                        ("stop", 0, 0.5), ("reverse", -speed, duration),
                                        ("stop-final", 0, 0.5)):
            a.controller.input_vel = target
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                tick(label, label in ("forward", "reverse"))
                assert a.current_state == 8 and a.motor.is_armed
                time.sleep(0.001)
            print(label, "velocity", e.vel_estimate, flush=True)
    finally:
        a.controller.input_vel = 0
        a.requested_state = 1
        time.sleep(0.2)
        if a.current_state == 1 and not a.motor.is_armed:
            a.motor.config.current_lim = limit
            a.config.enable_watchdog = False
            a.config.watchdog_timeout = original["timeout"]
            a.config.calibration_lockin.current = original["lockin_current"]
            a.controller.config.control_mode = original["control_mode"]
            a.controller.config.input_mode = original["input_mode"]
            if original["watchdog"]:
                a.watchdog_feed()
                a.config.enable_watchdog = True
        (output / "pwm-calibration-samples.json").write_text(json.dumps({"samples": samples, "trace": trace}))

    idle()
    mapping = fit_mapping(samples, e.config.pwm_counts_per_period,
                          e.pwm_duty_min_seen, e.pwm_duty_max_seen)
    print("mapping", mapping, flush=True)
    (output / "pwm-mapping.json").write_text(json.dumps(mapping, indent=2))
    for key in ("pwm_duty_min", "pwm_duty_max", "pwm_direction", "pwm_count_offset"):
        setattr(e.config, key, mapping[key])
    e.config.use_index = False
    e.config.pwm_phase_calibrated = True
    expected.update({f"{axis_name}.encoder.config.{key}": getattr(e.config, key)
                     for key in ("pwm_duty_min", "pwm_duty_max", "pwm_direction", "pwm_count_offset", "pwm_phase_calibrated", "use_index")})
    deadline = time.monotonic() + 3
    while not e.pwm_phase_initialized and time.monotonic() < deadline:
        time.sleep(0.01)
    assert e.pwm_phase_initialized and e.is_ready and not any(errors())
    save_reconnect()
    a, e = getattr(d, axis_name), getattr(d, axis_name).encoder
    deadline = time.monotonic() + 3
    while not e.is_ready and time.monotonic() < deadline:
        time.sleep(0.01)
    result = {"ready": e.is_ready, "pwm_initialized": e.pwm_phase_initialized,
              "index_found": e.index_found, "linear_count": e.shadow_count,
              "pwm_valid": e.pwm_valid, "errors": errors()}
    (output / "pwm-startup-result.json").write_text(json.dumps(result, indent=2))
    (output / "pwm-config.json").write_text(json.dumps(backup_config(d), indent=2))
    assert result["ready"] and result["pwm_initialized"] and not result["index_found"]
    assert not any(result["errors"]) # Shaft motion while rebooting may change linear count.
    print("STATIONARY STARTUP PASS", result, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--axis", type=int, choices=(0, 1), default=0)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    calibrate(args.serial, args.output, axis=args.axis)

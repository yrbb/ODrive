#!/usr/bin/env python3
"""Per-axis Hall+AB calibration; running this script WILL rotate the motor.

See docs/hall_ab_m0.md. Requires v1.1 dedicated-Hall firmware from this checkout.
No hardware is accessed on import or --help.
"""
import argparse
import concurrent.futures
import math
import threading
import time


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return value


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--axis", type=int, choices=(0, 1), default=0, help="axis to calibrate (default: 0)")
    selection.add_argument("--both", action="store_true", help="calibrate axis0 then axis1 with the same parameters")
    parser.add_argument("--serial", help="ODrive serial number (required if multiple boards are attached)")
    parser.add_argument("--cpr", type=int, required=True,
                        help="quadrature COUNTS per mechanical revolution, after x4; confirmed MT6835 setup: 16384 (do not multiply again)")
    parser.add_argument("--pole-pairs", type=int, default=20)
    parser.add_argument("--calibration-current", type=positive, required=True, help="A; explicitly chosen for your bench")
    parser.add_argument("--current-limit", type=positive, required=True, help="A; at least calibration current")
    parser.add_argument("--resistance-calib-max-voltage", type=positive, required=True, help="V; motor resistance test limit")
    parser.add_argument("--current-control-bandwidth", type=positive,
                        help="rad/s; omitted keeps the device's current setting")
    parser.add_argument("--hall-calib-max-error", type=positive,
                        help="electrical rad, below 0.5; omitted keeps the device's calibration tolerance")
    parser.add_argument("--bus-min", type=positive, required=True, help="DC undervoltage trip, V")
    parser.add_argument("--bus-max", type=positive, required=True, help="DC overvoltage trip, V")
    parser.add_argument("--regen-current", type=float, default=0.0, help="net current INTO supply trip limit, A; default 0")
    parser.add_argument("--brake-resistance", type=positive,
                        help="ohm; enable the connected brake resistor and set max_regen_current=0; omitted preserves brake settings")
    parser.add_argument("--timeout", type=positive, default=240.0, help="calibration timeout, seconds")
    args = parser.parse_args()
    if args.cpr <= 0 or args.pole_pairs <= 0:
        parser.error("CPR and pole pairs must be positive")
    if args.current_limit < args.calibration_current:
        parser.error("current limit must be at least calibration current")
    if args.bus_min >= args.bus_max:
        parser.error("bus-min must be below bus-max")
    if args.hall_calib_max_error is not None and args.hall_calib_max_error >= 0.5:
        parser.error("hall-calib-max-error must be below 0.5 electrical rad")
    if not math.isfinite(args.regen_current) or args.regen_current < 0:
        parser.error("regen-current must be finite and nonnegative")
    return args


def wait_until(predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError(description)
        time.sleep(0.05)


def verify_readback(device, expected):
    """A reboot is not proof of an NVM commit: verify before energizing."""
    for path, wanted in expected.items():
        value = device
        try:
            for part in path.split("."):
                value = getattr(value, part)
        except AttributeError as exc:
            raise RuntimeError("Missing configuration readback: " + path) from exc
        matches = (math.isclose(value, wanted, rel_tol=1e-5, abs_tol=1e-6)
                   if isinstance(wanted, float) else value == wanted)
        if not matches:
            raise RuntimeError("Configuration was not restored: {} expected {!r}, got {!r}".format(path, wanted, value))


def run(args):
    for axis_num in ((0, 1) if getattr(args, "both", False) else (getattr(args, "axis", 0),)):
        run_axis(args, axis_num)


def run_axis(args, axis_num):
    import odrive
    import fibre
    from odrive import enums as e
    from odrive.utils import dump_errors, get_serial_number_str_sync

    def connect(serial):
        # The legacy find_any timeout implementation is unreliable. Bound
        # discovery with its supported cancellation event instead.
        if hasattr(fibre, "Event"):
            cancellation = fibre.Event()
            cancel, cancelled = cancellation.set, cancellation.is_set
        else:
            # Newer odrive/Fibre releases accept a Future instead of Event.
            cancellation = concurrent.futures.Future()
            cancel, cancelled = cancellation.cancel, cancellation.done
        timer = threading.Timer(30.0, cancel)
        timer.start()
        try:
            while not cancelled():
                device = odrive.find_any(serial_number=serial, cancellation_token=cancellation)
                if device is None:
                    break
                try:
                    # USB is initialized before encoder setup and axis threads.
                    # Enumeration alone does not mean configuration is safe yet.
                    # uptime is published only after fully_booted becomes true
                    # in this firmware. The internal flag itself is not exported.
                    wait_until(lambda: device.system_stats.uptime > 0, 5, "Firmware boot did not complete")
                    return device
                except fibre.ObjectLostError:
                    # Discovery may briefly still contain the old rebooted object.
                    time.sleep(0.05)
            raise TimeoutError("ODrive discovery timed out")
        except concurrent.futures.CancelledError:
            raise TimeoutError("ODrive discovery timed out") from None
        finally:
            timer.cancel()

    axis_name = "axis{}".format(axis_num)
    other_name = "axis{}".format(1 - axis_num)
    device = connect(args.serial.upper() if args.serial else None)
    serial = get_serial_number_str_sync(device)
    if serial == "[unknown serial number]":
        raise RuntimeError("Cannot safely reconnect without the board serial number")
    print("Board {}: {} calibration WILL rotate in both directions.".format(serial, axis_name), flush=True)

    def errors():
        axis = getattr(device, axis_name)
        if device.error or axis.error or axis.motor.error or axis.encoder.error or axis.controller.error:
            dump_errors(device)
            raise RuntimeError("Board reported an error; calibration was not saved as valid")

    def save_and_reconnect(expected, edges=None):
        nonlocal device
        old_device = device
        # Fibre clears a lost object's class to EmptyInterface. Keep its loss
        # notification before saving, instead of dereferencing removed properties.
        lost_signal = getattr(old_device, "_on_lost", None)
        try:
            if not old_device.save_configuration():
                raise RuntimeError("save_configuration failed")
        except fibre.ObjectLostError:
            pass  # Saving intentionally reboots this firmware.

        def disconnected():
            if lost_signal is not None:
                return lost_signal.done()
            try:
                _ = old_device.vbus_voltage
                return False
            except fibre.ObjectLostError:
                return True

        wait_until(disconnected, 10, "Board did not reboot after saving")
        device = connect(serial)
        wait_until(lambda: all(axis.current_state == e.AXIS_STATE_IDLE
                              for axis in (device.axis0, device.axis1)), 5, "Reboot did not enter IDLE")
        verify_readback(device, expected)
        for edge, forward, reverse in preserved_edges:
            for reverse_direction, wanted in ((False, forward), (True, reverse)):
                value = getattr(device, other_name).encoder.get_hall_ab_edge(edge, reverse_direction)
                if not math.isclose(value, wanted, rel_tol=1e-5, abs_tol=1e-6):
                    raise RuntimeError("The other axis Hall edge table changed across reboot")
        if edges is not None:
            for edge, forward, reverse in edges:
                for direction, wanted in ((False, forward), (True, reverse)):
                    value = getattr(device, axis_name).encoder.get_hall_ab_edge(edge, direction)
                    if not math.isclose(value, wanted, rel_tol=1e-5, abs_tol=1e-6):
                        raise RuntimeError("Hall edge table was not restored from NVM")

    try:
        # Attribute check deliberately fails before changing an older firmware.
        _ = getattr(device, axis_name).encoder.hall_ab_calibrated
        if (not getattr(getattr(device, axis_name).encoder, "hall_ab_uses_dedicated_hall", False)
                or getattr(getattr(device, axis_name).encoder, "hall_ab_uses_m1_port", None) != bool(axis_num)):
            raise RuntimeError("This script requires v1.1 dedicated Hall with each axis using its own AB connector")
        # The stock host enum omits this local firmware extension. The routing
        # marker above verifies the profile that defines HALL_AB as mode 3.
        hall_ab_mode = getattr(e, "ENCODER_MODE_HALL_AB", 3)
        for axis in (device.axis0, device.axis1):
            axis.requested_state = e.AXIS_STATE_IDLE
        wait_until(lambda: all(axis.current_state == e.AXIS_STATE_IDLE
                              for axis in (device.axis0, device.axis1)), 5, "Could not enter IDLE")
        if not args.bus_min < device.vbus_voltage < args.bus_max:
            raise RuntimeError("Measured bus voltage is outside the selected trip limits")
        device.clear_errors()
        other = getattr(device, other_name)
        preserved = {}
        for component, fields in (
            ("encoder.config", ("mode", "cpr", "pre_calibrated", "direction", "phase_offset",
                                "phase_offset_float", "hall_polarity", "hall_polarity_calibrated")),
            ("motor.config", ("pole_pairs", "pre_calibrated", "current_lim")),
        ):
            obj = other
            for part in component.split("."):
                obj = getattr(obj, part)
            for field in fields:
                preserved[f"{other_name}.{component}.{field}"] = getattr(obj, field)
        preserved_edges = []
        if other.encoder.hall_ab_calibrated:
            preserved[f"{other_name}.encoder.hall_ab_calibrated"] = True
            preserved_edges = [(edge, other.encoder.get_hall_ab_edge(edge, False),
                                other.encoder.get_hall_ab_edge(edge, True)) for edge in range(6)]
        if args.brake_resistance is not None:
            device.config.brake_resistance = args.brake_resistance
            device.config.max_regen_current = 0.0
            device.config.enable_brake_resistor = True
        device.config.dc_bus_undervoltage_trip_level = args.bus_min
        device.config.dc_bus_overvoltage_trip_level = args.bus_max
        device.config.dc_max_negative_current = -args.regen_current
        axis = getattr(device, axis_name)
        axis.config.enable_watchdog = False  # No host heartbeat while rebooting in IDLE.
        axis.config.enable_step_dir = False
        axis.config.enable_sensorless_mode = False
        for name in ("startup_motor_calibration", "startup_encoder_index_search",
                     "startup_encoder_offset_calibration", "startup_homing", "startup_closed_loop_control"):
            setattr(axis.config, name, False)
        axis.controller.config.load_encoder_axis = axis_num
        axis.motor.config.pre_calibrated = False
        axis.encoder.config.pre_calibrated = False
        axis.encoder.config.mode = hall_ab_mode
        axis.encoder.config.cpr = args.cpr
        axis.encoder.config.use_index = False
        axis.encoder.config.hall_polarity_calibrated = False
        axis.encoder.config.calib_scan_omega = 4.0 * math.pi
        # Use the original offset scan's existing parameter, not a new scan algorithm.
        axis.encoder.config.calib_scan_distance = max(16.0 * math.pi, 4.0 * math.pi * args.pole_pairs)
        axis.encoder.config.calib_range = 0.02
        if args.hall_calib_max_error is not None:
            axis.encoder.config.hall_ab_calib_max_error = args.hall_calib_max_error
        axis.encoder.config.hall_ab_max_error = 0.9
        axis.encoder.config.hall_ab_correction_rate = 1.0
        axis.config.calibration_lockin.ramp_time = 1.0
        axis.config.calibration_lockin.ramp_distance = math.pi
        axis.config.calibration_lockin.accel = 20.0
        axis.motor.config.motor_type = e.MOTOR_TYPE_HIGH_CURRENT
        axis.motor.config.pole_pairs = args.pole_pairs
        axis.motor.config.calibration_current = args.calibration_current
        axis.motor.config.current_lim = args.current_limit
        axis.motor.config.resistance_calib_max_voltage = args.resistance_calib_max_voltage
        if args.current_control_bandwidth is not None:
            axis.motor.config.current_control_bandwidth = args.current_control_bandwidth
        expected = {
            "config.enable_brake_resistor": device.config.enable_brake_resistor,
            "config.brake_resistance": device.config.brake_resistance,
            "config.max_regen_current": device.config.max_regen_current,
            "config.dc_bus_undervoltage_trip_level": args.bus_min,
            "config.dc_bus_overvoltage_trip_level": args.bus_max,
            "config.dc_max_negative_current": -args.regen_current,
            f"{axis_name}.config.enable_step_dir": False,
            f"{axis_name}.config.enable_sensorless_mode": False,
            f"{axis_name}.controller.config.load_encoder_axis": axis_num,
            f"{axis_name}.encoder.config.mode": hall_ab_mode,
            f"{axis_name}.encoder.hall_ab_uses_m1_port": bool(axis_num),
            f"{axis_name}.encoder.hall_ab_uses_dedicated_hall": True,
            f"{axis_name}.encoder.config.cpr": args.cpr,
            f"{axis_name}.encoder.config.use_index": False,
            f"{axis_name}.encoder.config.pre_calibrated": False,
            f"{axis_name}.encoder.config.calib_scan_omega": 4.0 * math.pi,
            f"{axis_name}.encoder.config.calib_scan_distance": max(16.0 * math.pi, 4.0 * math.pi * args.pole_pairs),
            f"{axis_name}.encoder.config.calib_range": 0.02,
            f"{axis_name}.encoder.config.hall_ab_calib_max_error": axis.encoder.config.hall_ab_calib_max_error,
            f"{axis_name}.encoder.config.hall_ab_max_error": 0.9,
            f"{axis_name}.encoder.config.hall_ab_correction_rate": 1.0,
            f"{axis_name}.motor.config.motor_type": e.MOTOR_TYPE_HIGH_CURRENT,
            f"{axis_name}.motor.config.pole_pairs": args.pole_pairs,
            f"{axis_name}.motor.config.pre_calibrated": False,
            f"{axis_name}.motor.config.calibration_current": args.calibration_current,
            f"{axis_name}.motor.config.current_lim": args.current_limit,
            f"{axis_name}.motor.config.resistance_calib_max_voltage": args.resistance_calib_max_voltage,
            f"{axis_name}.motor.config.current_control_bandwidth": axis.motor.config.current_control_bandwidth,
        }
        expected.update(preserved)
        # Encoder mode and hardware setup are latched at boot.
        save_and_reconnect(expected)
        errors()
        axis = getattr(device, axis_name)
        axis.config.watchdog_timeout = 2.0
        axis.watchdog_feed()
        axis.config.enable_watchdog = True
        print("Running motor -> Hall polarity -> AB offset -> bidirectional Hall edge calibration...", flush=True)
        # Sequence the four states explicitly to verify every stage's result.
        deadline = time.monotonic() + args.timeout
        for state in (e.AXIS_STATE_MOTOR_CALIBRATION,
                      e.AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION,
                      e.AXIS_STATE_ENCODER_OFFSET_CALIBRATION,
                      e.AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION):
            errors()
            if time.monotonic() >= deadline:
                raise TimeoutError("Calibration timed out")
            axis.watchdog_feed()
            axis.requested_state = state

            def started():
                axis.watchdog_feed()
                errors()
                return axis.current_state == state

            wait_until(started, min(5, max(0, deadline - time.monotonic())), "Calibration did not start")

            def finished():
                axis.watchdog_feed()
                errors()
                return axis.current_state == e.AXIS_STATE_IDLE

            wait_until(finished, max(0, deadline - time.monotonic()), "Calibration timed out")
            errors()
            # The original state machine also returns to IDLE when a routine
            # returns false without setting an error (for example cancellation).
            # Require this stage's result before commanding any further motion.
            if state == e.AXIS_STATE_MOTOR_CALIBRATION and not axis.motor.is_calibrated:
                raise RuntimeError("Motor calibration stopped without a valid result")
            if (state == e.AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION
                    and not axis.encoder.config.hall_polarity_calibrated):
                raise RuntimeError("Hall polarity calibration stopped without a valid result")
            if (state == e.AXIS_STATE_ENCODER_OFFSET_CALIBRATION
                    and (not axis.encoder.is_ready or axis.encoder.config.direction not in (-1, 1))):
                raise RuntimeError("AB offset calibration stopped without a valid reference")
            if (state == e.AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION
                    and not axis.encoder.hall_ab_calibrated):
                raise RuntimeError("Hall edge calibration stopped without a valid table")
        errors()
        axis.config.enable_watchdog = False  # Confirmed IDLE; safe to print/save/reboot.
        wait_until(lambda: axis.encoder.is_ready, 3, "Calibrated phase did not become ready")
        errors()
        if not axis.encoder.hall_ab_calibrated or not axis.encoder.is_ready or not axis.motor.is_calibrated:
            raise RuntimeError("Calibration completed without valid motor/Hall+AB results")
        print("AB direction:", axis.encoder.config.direction,
              "Hall direction:", axis.encoder.hall_ab_hall_direction,
              "spread (electrical rad):", axis.encoder.hall_ab_calib_spread)
        edges = []
        for edge in range(6):
            forward = axis.encoder.get_hall_ab_edge(edge, False)
            reverse = axis.encoder.get_hall_ab_edge(edge, True)
            edges.append((edge, forward, reverse))
            print("edge {}: forward={:.6f}, reverse={:.6f}".format(edge,
                  forward, reverse))
        axis.motor.config.pre_calibrated = True
        axis.encoder.config.pre_calibrated = True
        if not axis.encoder.config.pre_calibrated:
            raise RuntimeError("Firmware rejected pre_calibrated")
        expected.update({
            f"{axis_name}.motor.config.pre_calibrated": True,
            f"{axis_name}.motor.is_calibrated": True,
            f"{axis_name}.encoder.config.pre_calibrated": True,
            f"{axis_name}.encoder.config.hall_polarity_calibrated": True,
            f"{axis_name}.encoder.config.hall_polarity": axis.encoder.config.hall_polarity,
            f"{axis_name}.encoder.config.direction": axis.encoder.config.direction,
            f"{axis_name}.encoder.hall_ab_calibrated": True,
            f"{axis_name}.encoder.hall_ab_hall_direction": axis.encoder.hall_ab_hall_direction,
            f"{axis_name}.encoder.hall_ab_calib_spread": axis.encoder.hall_ab_calib_spread,
        })
        save_and_reconnect(expected, edges)
        errors()
        wait_until(lambda: getattr(device, axis_name).encoder.is_ready, 3, "Hall startup reference did not become ready")
        errors()
        if not getattr(device, axis_name).encoder.hall_ab_calibrated or getattr(device, axis_name).current_state != e.AXIS_STATE_IDLE:
            raise RuntimeError("Unexpected post-reboot state")
        print("Saved and rebooted: {} is IDLE with a stationary Hall reference. No closed-loop motion commanded.".format(axis_name))
        print("phase_locked remains false until enough normal-motion Hall edges have corrected the initial angle.")
    finally:
        # Also stop on Ctrl-C, timeout or any calibration error.
        for name in ("axis0", "axis1"):
            try:
                getattr(device, name).requested_state = e.AXIS_STATE_IDLE
            except Exception:
                pass  # May be disconnected/rebooting; firmware boots into IDLE.


if __name__ == "__main__":
    run(arguments())

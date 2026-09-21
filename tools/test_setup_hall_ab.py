"""Host-only checks of calibration sequencing and failure handling; no USB."""
import contextlib
import concurrent.futures
import copy
import io
import threading
import types
import unittest
from unittest.mock import patch

import setup_hall_ab


class Lost(Exception):
    pass


def axis():
    return types.SimpleNamespace(
        config=types.SimpleNamespace(calibration_lockin=types.SimpleNamespace()),
        controller=types.SimpleNamespace(config=types.SimpleNamespace(), error=0),
        motor=types.SimpleNamespace(config=types.SimpleNamespace(pre_calibrated=False, current_control_bandwidth=250), error=0, is_calibrated=True),
        encoder=types.SimpleNamespace(config=types.SimpleNamespace(pre_calibrated=False, direction=1, hall_polarity=0, hall_ab_calib_max_error=0.25),
            error=0, hall_ab_calibrated=False, hall_ab_uses_m1_port=True, is_ready=True, hall_ab_hall_direction=1,
            hall_ab_calib_spread=0.01, get_hall_ab_edge=lambda edge, reverse: edge * 1.047),
        current_state=1, requested_state=1, error=0, watchdog_feed=lambda: None)


class Board:
    def __init__(self):
        self.axis0, self.axis1 = axis(), axis()
        self.config = types.SimpleNamespace(enable_brake_resistor=False, brake_resistance=2.0,
                                            max_regen_current=0.2)
        # The firmware exports uptime, but not its internal fully_booted flag.
        self.system_stats = types.SimpleNamespace(uptime=2000)
        self.error = 0
        self.lost = False
        self.saved = []
        self.next_boot = None
        self.corrupt_save = None
        self.calibration_requests = []
        self._on_lost = concurrent.futures.Future()
        self.empty_on_loss = False

    @property
    def vbus_voltage(self):
        if self.lost:
            if self.empty_on_loss:
                raise AttributeError("'EmptyInterface' object has no attribute 'vbus_voltage'")
            raise Lost()
        return 24.0

    def clear_errors(self):
        if not self.system_stats.uptime:
            raise RuntimeError("Configuration attempted before firmware initialization")

    def save_configuration(self):
        self.saved.append((self.axis0.motor.config.pre_calibrated, self.axis0.encoder.config.pre_calibrated))
        next_boot = self.next_boot
        if next_boot:
            next_boot.config = copy.deepcopy(self.config)
            for name in ("axis0", "axis1"):
                src, dst = getattr(self, name), getattr(next_boot, name)
                dst.config = copy.deepcopy(src.config)
                for component in ("encoder", "motor", "controller"):
                    getattr(dst, component).config = copy.deepcopy(getattr(src, component).config)
                dst.motor.is_calibrated = dst.motor.config.pre_calibrated
                dst.encoder.hall_ab_calibrated = src.encoder.hall_ab_calibrated
            if self.corrupt_save:
                self.corrupt_save(next_boot)
        self.lost = True
        self._on_lost.set_result(None)
        raise Lost()


class CalibrationTests(unittest.TestCase):
    def exercise(self, failed=False, pending_boot=False, delayed_ready=False, transport_failure=None,
                 corrupt_first=None, corrupt_final=None, failed_stage=4, silent_stop_stage=None,
                 calibration_options=False, brake_resistance=None, initial_brake=False, m1_port=True,
                 modern_fibre=False, empty_on_loss=False):
        boards = [Board(), Board(), Board()]
        for board in boards:
            board.empty_on_loss = empty_on_loss
        boards[0].config.enable_brake_resistor = initial_brake
        if m1_port is None:
            del boards[0].axis0.encoder.hall_ab_uses_m1_port
        else:
            boards[0].axis0.encoder.hall_ab_uses_m1_port = m1_port
        for i in range(2):
            boards[i].next_boot = boards[i + 1]
        boards[0].corrupt_save = corrupt_first
        boards[1].corrupt_save = corrupt_final
        if pending_boot:
            for board in boards:
                board.system_stats.uptime = 0
        enums = types.SimpleNamespace(AXIS_STATE_IDLE=1, AXIS_STATE_MOTOR_CALIBRATION=4,
                                      AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION=12,
                                      AXIS_STATE_ENCODER_OFFSET_CALIBRATION=7,
                                      AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION=13,
                                      ENCODER_MODE_HALL_AB=3, MOTOR_TYPE_HIGH_CURRENT=0)
        modules = {
            "odrive": types.SimpleNamespace(enums=enums, find_any=lambda **kw: remaining.pop(0)),
            "fibre": types.SimpleNamespace(Event=threading.Event, ObjectLostError=Lost),
            "odrive.utils": types.SimpleNamespace(dump_errors=lambda dev: None,
                                                    get_serial_number_str_sync=lambda dev: "ABCD")}
        if modern_fibre:
            del modules['fibre'].Event
            del enums.ENCODER_MODE_HALL_AB
            def modern_find(**kw):
                self.assertIsInstance(kw['cancellation_token'], concurrent.futures.Future)
                return remaining.pop(0)
            modules['odrive'].find_any = modern_find
        remaining = list(boards)
        args = types.SimpleNamespace(serial=None, cpr=16384, pole_pairs=20, calibration_current=2,
            current_limit=3, bus_min=20, bus_max=28, regen_current=0, resistance_calib_max_voltage=2, timeout=10,
            brake_resistance=brake_resistance,
            current_control_bandwidth=100 if calibration_options else None,
            hall_calib_max_error=0.3 if calibration_options else None)

        def wait(predicate, timeout, description):
            if description == "Firmware boot did not complete":
                for board in boards:
                    if not board.lost:
                        board.system_stats.uptime = 2000
            if description == "Calibration did not start":
                self.assertTrue(boards[1].axis0.config.enable_watchdog)
                self.assertEqual(boards[1].axis0.config.watchdog_timeout, 2.0)
                requested = boards[1].axis0.requested_state
                boards[1].calibration_requests.append(requested)
                boards[1].axis0.current_state = requested
                # Model the firmware's prerequisite rejection as well, so a
                # host regression is caught at the extra request, not hidden by
                # an unrealistically successful later calibration.
                if requested in (12, 7) and not boards[1].axis0.motor.is_calibrated:
                    boards[1].axis0.error = 1
                if requested == 13 and (not boards[1].axis0.encoder.config.hall_polarity_calibrated
                                        or not boards[1].axis0.encoder.is_ready):
                    boards[1].axis0.encoder.error = 1
                if requested == 12:
                    boards[1].axis0.encoder.config.hall_polarity_calibrated = False
                if requested == 7:
                    boards[1].axis0.encoder.is_ready = False
            # Drive only the asynchronous calibration completion; reboot and
            # validation predicates still inspect the same objects as production.
            if description == "Calibration timed out":
                if transport_failure:
                    raise transport_failure("simulated transport/host timeout")
                boards[1].axis0.current_state = 1
                requested = boards[1].axis0.requested_state
                if requested != silent_stop_stage:
                    if requested == 4:
                        boards[1].axis0.motor.is_calibrated = True
                    elif requested == 12:
                        boards[1].axis0.encoder.config.hall_polarity_calibrated = True
                    elif requested == 7:
                        boards[1].axis0.encoder.is_ready = True
                    elif requested == 13:
                        boards[1].axis0.encoder.hall_ab_calibrated = True
                        boards[1].axis0.encoder.is_ready = not delayed_ready
                if failed and boards[1].axis0.requested_state == failed_stage:
                    boards[1].axis0.encoder.error = 1
            if description == "Calibrated phase did not become ready":
                boards[1].axis0.encoder.is_ready = True
            if not predicate():
                raise TimeoutError(description)

        with patch.dict("sys.modules", modules), patch.object(setup_hall_ab, "wait_until", wait), \
                contextlib.redirect_stdout(io.StringIO()):
            if failed or transport_failure or corrupt_first or corrupt_final or silent_stop_stage or not m1_port:
                with self.assertRaises(transport_failure or RuntimeError):
                    setup_hall_ab.run(args)
            else:
                setup_hall_ab.run(args)
        return boards

    def test_empty_interface_after_save_reconnects_before_calibration(self):
        boards = self.exercise(empty_on_loss=True)
        self.assertEqual(boards[1].calibration_requests, [4, 12, 7, 13])
        self.assertTrue(boards[2].axis0.encoder.config.pre_calibrated)

    def test_modern_fibre_future_cancellation_and_local_mode(self):
        boards = self.exercise(modern_fibre=True, empty_on_loss=True)
        self.assertEqual(boards[1].calibration_requests, [4, 12, 7, 13])
        self.assertTrue(boards[2].axis0.encoder.config.pre_calibrated)

    def test_brake_option_enables_dissipation_and_survives_both_reboots(self):
        boards = self.exercise(brake_resistance=1.5)
        for board in boards:
            self.assertTrue(board.config.enable_brake_resistor)
            self.assertEqual(board.config.brake_resistance, 1.5)
            self.assertEqual(board.config.max_regen_current, 0)

    def test_omitted_brake_option_preserves_existing_dissipation(self):
        boards = self.exercise(initial_brake=True)
        for board in boards:
            self.assertTrue(board.config.enable_brake_resistor)
            self.assertEqual(board.config.brake_resistance, 2.0)
            self.assertEqual(board.config.max_regen_current, 0.2)

    def test_brake_disabled_by_old_firmware_after_reboot_prevents_motion(self):
        boards = self.exercise(brake_resistance=2.0, corrupt_first=lambda board:
                               setattr(board.config, "enable_brake_resistor", False))
        self.assertEqual(boards[1].calibration_requests, [])
        self.assertEqual(boards[1].saved, [])

    def test_wrong_or_legacy_wiring_firmware_rejected_before_configuration(self):
        for marker in (False, None):
            with self.subTest(marker=marker):
                boards = self.exercise(m1_port=marker, brake_resistance=2.0)
                self.assertFalse(boards[0].config.enable_brake_resistor)
                self.assertEqual(boards[0].saved, [])
                self.assertEqual(boards[0].calibration_requests, [])

    def test_calibration_options_are_saved_and_restored(self):
        boards = self.exercise(calibration_options=True)
        for board in boards[1:]:
            self.assertEqual(board.axis0.motor.config.current_control_bandwidth, 100)
            self.assertEqual(board.axis0.encoder.config.hall_ab_calib_max_error, 0.3)

    def test_omitted_calibration_options_preserve_device_settings(self):
        boards = self.exercise()
        for board in boards[1:]:
            self.assertEqual(board.axis0.motor.config.current_control_bandwidth, 250)
            self.assertEqual(board.axis0.encoder.config.hall_ab_calib_max_error, 0.25)

    def test_valid_results_saved_only_after_complete_calibration_and_reboot(self):
        boards = self.exercise()
        self.assertEqual(boards[0].saved, [(False, False)])
        self.assertEqual(boards[1].saved, [(True, True)])
        self.assertEqual(boards[2].axis0.requested_state, 1)
        self.assertEqual(boards[2].axis1.requested_state, 1)
        self.assertFalse(boards[0].axis0.config.startup_closed_loop_control)
        self.assertFalse(boards[0].config.enable_brake_resistor)
        self.assertFalse(boards[1].axis0.config.enable_watchdog)
        self.assertEqual(boards[1].calibration_requests, [4, 12, 7, 13])
        self.assertAlmostEqual(boards[1].axis0.encoder.config.calib_scan_distance, 80 * 3.141592653589793)

    def test_calibration_error_stops_without_saving_valid_flags(self):
        boards = self.exercise(failed=True)
        self.assertEqual(boards[0].saved, [(False, False)])
        self.assertEqual(boards[1].saved, [])
        self.assertEqual(boards[1].axis0.requested_state, 1)
        self.assertEqual(boards[1].axis1.requested_state, 1)
        self.assertTrue(boards[1].axis0.config.enable_watchdog)

    def test_each_stage_failure_prevents_later_stages(self):
        stages = [4, 12, 7, 13]
        for i, stage in enumerate(stages):
            with self.subTest(stage=stage):
                boards = self.exercise(failed=True, failed_stage=stage)
                self.assertEqual(boards[1].calibration_requests, stages[:i + 1])
                self.assertEqual(boards[1].saved, [])

    def test_idle_without_error_is_not_proof_of_stage_success(self):
        stages = [4, 12, 7, 13]
        for i, stage in enumerate(stages):
            with self.subTest(stage=stage):
                boards = self.exercise(silent_stop_stage=stage)
                self.assertEqual(boards[1].calibration_requests, stages[:i + 1])
                self.assertEqual(boards[1].saved, [])
                self.assertTrue(boards[1].axis0.config.enable_watchdog)

    def test_wait_timeout_is_bounded(self):
        with patch.object(setup_hall_ab.time, "monotonic", side_effect=[0, 0.5, 2]), \
                patch.object(setup_hall_ab.time, "sleep"):
            with self.assertRaises(TimeoutError):
                setup_hall_ab.wait_until(lambda: False, 1, "test timeout")

    def test_usb_enumeration_waits_for_firmware_boot(self):
        boards = self.exercise(pending_boot=True)
        self.assertEqual(boards[1].saved, [(True, True)])

    def test_calibration_waits_for_three_sample_reference(self):
        boards = self.exercise(delayed_ready=True)
        self.assertEqual(boards[1].saved, [(True, True)])

    def test_disconnect_retains_device_watchdog_and_does_not_save(self):
        boards = self.exercise(transport_failure=Lost)
        self.assertTrue(boards[1].axis0.config.enable_watchdog)
        self.assertEqual(boards[1].saved, [])

    def test_host_timeout_stops_and_retains_device_watchdog(self):
        boards = self.exercise(transport_failure=TimeoutError)
        self.assertTrue(boards[1].axis0.config.enable_watchdog)
        self.assertEqual(boards[1].axis0.requested_state, 1)
        self.assertEqual(boards[1].saved, [])

    def test_failed_first_save_cannot_calibrate_at_default_current(self):
        boards = self.exercise(corrupt_first=lambda board:
                               setattr(board.axis0.motor.config, "calibration_current", 10.0))
        self.assertEqual(boards[1].saved, [])
        self.assertEqual(boards[1].axis0.current_state, 1)
        self.assertFalse(boards[1].axis0.config.enable_watchdog)

    def test_failed_final_save_does_not_report_success(self):
        boards = self.exercise(corrupt_final=lambda board:
                               setattr(board.axis0.encoder.config, "pre_calibrated", False))
        self.assertEqual(boards[2].axis0.requested_state, 1)

    def test_stale_hall_edge_table_after_reboot_is_rejected(self):
        boards = self.exercise(corrupt_final=lambda board:
            setattr(board.axis0.encoder, "get_hall_ab_edge", lambda edge, reverse: edge * 1.047 + 0.2))
        self.assertEqual(boards[2].axis0.requested_state, 1)

    def test_readback_accepts_float32_roundoff_but_rejects_nan(self):
        board = types.SimpleNamespace(value=12.566370964050293)
        setup_hall_ab.verify_readback(board, {"value": 4 * 3.141592653589793})
        board.value = float("nan")
        with self.assertRaises(RuntimeError):
            setup_hall_ab.verify_readback(board, {"value": 12.0})


if __name__ == "__main__":
    unittest.main()

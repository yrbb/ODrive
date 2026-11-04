import math
import unittest

from tools.encoder_pwm_phase_calibrate import fit_mapping


class PwmMappingTest(unittest.TestCase):
    def test_both_directions_and_wrapped_count(self):
        for direction in (-1, 1):
            samples = []
            for i in range(600):
                duty = 0.02 + 0.96 * (i + 0.5) / 600
                # An independent known signal crosses count zero and contains
                # quadrature quantisation; it is not already an unwrapped fit.
                count = round(800 + direction * 1024 * (duty - 0.02) / 0.96)
                samples.append((count % 1024, duty))
            model = fit_mapping(samples, 1024, 0.02, 0.98)
            self.assertEqual(model["pwm_direction"], direction)
            self.assertAlmostEqual(model["pwm_count_offset"], 800, delta=0.1)
            self.assertAlmostEqual(model["pwm_duty_max"] - model["pwm_duty_min"], 0.96, delta=0.001)
            self.assertLess(model["rms_counts"], 0.5)

    def test_missing_coverage_and_invalid_samples(self):
        with self.assertRaises(ValueError):
            fit_mapping([(0, 0.5)] * 300, 1024, 0.02, 0.98)
        with self.assertRaises(ValueError):
            fit_mapping([(0, math.nan)] * 300, 1024, 0.02, 0.98)
        with self.assertRaises(ValueError):
            fit_mapping([(0, 0.5)], 1024, 0.02, 0.98)

    def test_wrong_signal_is_rejected(self):
        samples = [(i % 17, 0.02 + 0.96 * i / 299) for i in range(300)]
        with self.assertRaises(ValueError):
            fit_mapping(samples, 1024, 0.02, 0.98)

class CalibrationFlowTest(unittest.TestCase):
    def exercise(self, selected, corrupt=False):
        import contextlib
        import io
        import tempfile
        import types
        from pathlib import Path
        from unittest.mock import patch
        from tools.encoder_pwm_phase_calibrate import calibrate
        N = types.SimpleNamespace
        clock = [0.0]
        class Encoder:
            def __init__(self, i):
                class Config:
                    def __setattr__(cfg, name, value):
                        object.__setattr__(cfg, name, value)
                        if name == 'pwm_phase_calibrated' and value:
                            self.pwm_phase_initialized = self.is_ready = True
                self.config = Config()
                for k, v in dict(mode=4,cpr=20480,pre_calibrated=True,use_index=True,use_index_offset=True,
                    phase_offset=17+i,phase_offset_float=.25,direction=1,index_offset=0,
                    pwm_gpio_pin=1+i,pwm_phase_calibrated=False,pwm_counts_per_period=1024,
                    pwm_duty_min=.02,pwm_duty_max=.98,pwm_direction=1,pwm_count_offset=0).items():
                    setattr(self.config,k,v)
                self.reboot_required=False;self.error=0;self.is_ready=False;self.index_found=False;self.pwm_phase_initialized=False
                self.shadow_count=0;self.vel_estimate=0;self.pwm_duty_min_seen=.02;self.pwm_duty_max_seen=.98
                self.pwm_valid=True;self.sequence=0
            def get_pwm_sample(self):
                self.sequence+=1
                duty=.02+.96*((self.sequence%600)+.5)/600
                count=round(800+1024*(duty-.02)/.96)
                return self.sequence,duty,count,True
        class Axis:
            def __init__(self,i):
                self.encoder=Encoder(i);self.error=0;self.current_state=1;self.moves=0
                self.motor=N(is_armed=False,error=0,config=N(pre_calibrated=True,pole_pairs=20,current_lim=3))
                self.config=N(startup_closed_loop_control=False,startup_encoder_index_search=False,
                    startup_motor_calibration=False,startup_encoder_offset_calibration=False,
                    enable_watchdog=False,watchdog_timeout=2,calibration_lockin=N(current=1))
                self.controller=N(error=0,input_vel=0,config=N(control_mode=2,input_mode=1))
            def watchdog_feed(self): pass
            def __setattr__(self,name,value):
                object.__setattr__(self,name,value)
                if name=='requested_state':
                    if value==6:
                        self.encoder.index_found=self.encoder.is_ready=True;self.moves+=1
                        self.current_state=1
                    elif value==8:
                        self.current_state=8;self.motor.is_armed=True;self.moves+=1
                    elif value==1:
                        self.current_state=1;self.motor.is_armed=False
        axes=[Axis(0),Axis(1)]
        device=N(axis0=axes[0],axis1=axes[1],error=0,vbus_voltage=28,system_stats=N(uptime=100),
                 config=N(dc_bus_undervoltage_trip_level=20,dc_bus_overvoltage_trip_level=32),clear_errors=lambda:None)
        saves=[]
        def save():
            saves.append(1)
            for a in axes:
                a.current_state=1;a.motor.is_armed=False;a.encoder.index_found=False
                a.encoder.is_ready=a.encoder.pwm_phase_initialized=a.encoder.config.pwm_phase_calibrated
            if corrupt and len(saves)==1: axes[selected].encoder.config.phase_offset+=1
            return True
        device.config.enable_uart_a=False
        device.save_configuration=save
        package=types.ModuleType('odrive');package.enums=N(ENCODER_MODE_ABZP=4)
        package.find_any=lambda **kwargs:device
        legacy=types.ModuleType('odrive.legacy_config');legacy.backup_config=lambda _:{}
        with tempfile.TemporaryDirectory() as tmp, patch.dict('sys.modules',{'odrive':package,'odrive.legacy_config':legacy}), \
             patch('tools.encoder_pwm_phase_calibrate.time.monotonic',lambda:clock[0]), \
             patch('tools.encoder_pwm_phase_calibrate.time.sleep',lambda seconds:clock.__setitem__(0,clock[0]+seconds)), \
             contextlib.redirect_stdout(io.StringIO()):
            if corrupt:
                with self.assertRaisesRegex(RuntimeError,'Configuration was not restored'):
                    calibrate('SERIAL',Path(tmp),axis=selected)
                self.assertEqual(axes[selected].moves,0)
            else:
                calibrate('SERIAL',Path(tmp),axis=selected)
                self.assertEqual(len(saves),2)
                self.assertTrue(axes[selected].encoder.config.pwm_phase_calibrated)
                self.assertFalse(axes[selected].encoder.config.use_index)
                self.assertEqual(axes[selected].current_state,1)
                self.assertEqual(axes[1-selected].moves,0)
                self.assertTrue(axes[1-selected].encoder.config.use_index)
                self.assertFalse(axes[1-selected].encoder.config.pwm_phase_calibrated)
    def test_axis0_and_axis1(self):
        for axis in (0,1):
            with self.subTest(axis=axis): self.exercise(axis)
    def test_lost_reference_cannot_start_motion(self):
        self.exercise(1,corrupt=True)


if __name__ == "__main__":
    unittest.main()

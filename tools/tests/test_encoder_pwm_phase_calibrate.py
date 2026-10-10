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


if __name__ == "__main__":
    unittest.main()

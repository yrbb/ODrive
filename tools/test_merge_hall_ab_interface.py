"""Check that the optional interface extends, and never alters, the stable API."""
import unittest
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Firmware"))
from hall_ab_interface import merge


class InterfaceTests(unittest.TestCase):
    def test_existing_fields_cannot_be_replaced(self):
        with self.assertRaises(ValueError):
            merge({"config": {"gain": 1}}, {"config": {"gain": 2}})

    def test_input_is_unchanged(self):
        base = {"config": {"gain": 1}}
        result = merge(base, {"config": {"new": 2}})
        self.assertEqual(base, {"config": {"gain": 1}})
        self.assertEqual(result, {"config": {"gain": 1, "new": 2}})

    def test_real_overlay_adds_only_hall_ab_entries(self):
        root = Path(__file__).resolve().parents[1] / "Firmware"
        base = yaml.safe_load((root / "odrive-interface.yaml").read_text())
        extension = yaml.safe_load((root / "hall_ab_interface.yaml").read_text())
        result = merge(base, extension)
        mode = "ODrive.Encoder.Mode"
        self.assertNotIn("HALL_AB", base["valuetypes"][mode]["values"])
        self.assertEqual(result["valuetypes"][mode]["values"]["HALL_AB"]["value"], 3)
        for name, value in base["valuetypes"][mode]["values"].items():
            self.assertEqual(result["valuetypes"][mode]["values"][name], value)


if __name__ == "__main__":
    unittest.main()

"""Check the real HAL configuration for the Hall/AB and legacy builds.

The hardware regression is the bounded velocity probe documented in analysis/.
This check prevents applying its Flash workaround to the stable legacy build or
accidentally disabling the caches needed by the control-loop timing budget.
"""
import os
from pathlib import Path
import shutil
import subprocess
import unittest


FIRMWARE = Path(__file__).resolve().parents[1] / "Firmware"


class AdcPrefetchProfileTests(unittest.TestCase):
    def profile(self, feature):
        compiler = os.environ.get("ARM_GCC") or shutil.which("arm-none-eabi-gcc")
        if not compiler:
            self.skipTest("arm-none-eabi-gcc is required")
        command = [compiler, "-E", "-dM", "-x", "c", "-mcpu=cortex-m4",
                   "-mthumb", "-DSTM32F405xx"]
        if feature is not None:
            command.append(f"-DHALL_AB_M0_TEST={feature}")
        for include in ["Board/v3/Inc", "ThirdParty/STM32F4xx_HAL_Driver/Inc",
                        "ThirdParty/CMSIS/Device/ST/STM32F4xx/Include",
                        "ThirdParty/CMSIS/Include"]:
            command += ["-I", str(FIRMWARE / include)]
        command += ["-include", "stm32f4xx_hal_conf.h", "-"]
        output = subprocess.check_output(command, input="", text=True)
        macros = dict(line.removeprefix("#define ").split(" ", 1)
                      for line in output.splitlines() if line.startswith("#define ")
                      and " " in line.removeprefix("#define "))
        return {name: int(macros[name].rstrip("ULul"), 0) for name in
                ["PREFETCH_ENABLE", "INSTRUCTION_CACHE_ENABLE", "DATA_CACHE_ENABLE"]}

    def test_hall_ab_disables_prefetch_but_keeps_both_caches(self):
        self.assertEqual(self.profile(1), {"PREFETCH_ENABLE": 0,
                         "INSTRUCTION_CACHE_ENABLE": 1, "DATA_CACHE_ENABLE": 1})

    def test_explicit_legacy_preserves_original_flash_profile(self):
        self.assertEqual(self.profile(0), {"PREFETCH_ENABLE": 1,
                         "INSTRUCTION_CACHE_ENABLE": 1, "DATA_CACHE_ENABLE": 1})

    def test_default_build_preserves_original_flash_profile(self):
        self.assertEqual(self.profile(None), {"PREFETCH_ENABLE": 1,
                         "INSTRUCTION_CACHE_ENABLE": 1, "DATA_CACHE_ENABLE": 1})


if __name__ == "__main__":
    unittest.main()

"""Regression check of the real HWCDC ISR, including the pre-fix failure."""

import os
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
PATCH = runpy.run_path(str(ROOT / 'scripts' / 'patch_hwcdc.py'))
CORE = Path(os.environ.get('PLATFORMIO_CORE_DIR', Path.home() / '.platformio'))
DRIVER = CORE / 'packages/framework-arduinoespressif32/cores/esp32/HWCDC.cpp'


class HwcdcPatchTests(unittest.TestCase):
    def test_rejects_unknown_framework_source(self):
        with self.assertRaisesRegex(RuntimeError, 'HWCDC.cpp changed'):
            PATCH['patch_source'](b'changed framework')

    @unittest.skipUnless(DRIVER.is_file() and shutil.which('g++'),
                         'requires installed PlatformIO Arduino core and g++')
    def test_full_packet_completes_only_with_idle_zlp(self):
        original = DRIVER.read_bytes()
        patched = PATCH['patch_source'](original)
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            for label, source, expected_zlp in [('original', original, 0),
                                                 ('fixed', patched, 1)]:
                with self.subTest(driver=label):
                    text = source.decode()
                    start = text.index('static void hw_cdc_isr_handler(')
                    end = text.index('\nbool HWCDC::isPlugged', start)
                    (directory / 'hwcdc_isr.inc').write_text(text[start:end])
                    binary = directory / label
                    compiled = subprocess.run(
                        ['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                         '-Wno-unused-parameter', f'-DEXPECT_ZLP={expected_zlp}',
                         '-I', str(directory), str(ROOT / 'tests/test_hwcdc_isr.cpp'),
                         '-o', str(binary)], capture_output=True, text=True, timeout=30,
                    )
                    self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
                    tested = subprocess.run([str(binary)], capture_output=True,
                                            text=True, timeout=5)
                    self.assertEqual(tested.returncode, 0, tested.stdout + tested.stderr)

    @unittest.skipUnless(DRIVER.is_file() and shutil.which('g++'),
                         'requires installed PlatformIO Arduino core and g++')
    def test_sof_gaps_must_be_consecutive_to_disconnect(self):
        original = DRIVER.read_bytes()
        patched = PATCH['patch_source'](original)
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            for label, source, fixed in [('original', original, 0), ('fixed', patched, 1)]:
                with self.subTest(driver=label):
                    text = source.decode()
                    start = text.index('static void IRAM_ATTR usb_serial_jtag_sof_tick_hook(')
                    end = text.index('// runs on Core 0', start)
                    (directory / 'hwcdc_sof.inc').write_text(text[start:end])
                    binary = directory / label
                    compiled = subprocess.run(
                        ['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                         f'-DEXPECT_FIXED={fixed}', '-I', str(directory),
                         str(ROOT / 'tests/test_hwcdc_sof.cpp'), '-o', str(binary)],
                        capture_output=True, text=True, timeout=30,
                    )
                    self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
                    tested = subprocess.run([str(binary)], capture_output=True,
                                            text=True, timeout=5)
                    self.assertEqual(tested.returncode, 0, tested.stdout + tested.stderr)


if __name__ == '__main__':
    unittest.main()

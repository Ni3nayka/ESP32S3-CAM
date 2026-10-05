"""Native C++ checks using SDK cJSON headers and host libcjson (optional)."""
import ctypes.util
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CORE = Path(os.environ.get('PLATFORMIO_CORE_DIR', Path.home() / '.platformio'))
INCLUDE = CORE / 'packages/framework-arduinoespressif32/tools/sdk/esp32s3/include/json/cJSON'
LIBRARY = ctypes.util.find_library('cjson')


class NativeConfigTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('g++') and LIBRARY and (INCLUDE / 'cJSON.h').exists(),
                         'requires g++, host libcjson and PlatformIO SDK headers')
    def test_configuration_contract(self):
        with tempfile.TemporaryDirectory() as path:
            binary = Path(path) / 'config_test'
            subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT / 'tests/stubs'), '-I', str(INCLUDE),
                            str(ROOT / 'tests/test_config.cpp'), '-l:' + LIBRARY,
                            '-o', str(binary)], check=True, capture_output=True, timeout=30)
            subprocess.run([str(binary)], check=True, capture_output=True, timeout=5)

    @unittest.skipUnless(shutil.which('g++') and LIBRARY and (INCLUDE / 'cJSON.h').exists(),
                         'requires g++, host libcjson and PlatformIO SDK headers')
    def test_apply_rollback_reset_and_single_transport(self):
        source = (ROOT / 'src/control.inc').read_text()
        apply = source[source.index('bool applySettings('):source.index('\nvoid sendControl(')]
        control = source[source.index('void processControl('):source.index('\nvoid tcpCommand(')]
        with tempfile.TemporaryDirectory() as path:
            path = Path(path)
            (path / 'lifecycle.inc').write_text(apply + control)
            binary = path / 'lifecycle_test'
            subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT / 'tests/stubs'), '-I', str(INCLUDE), '-I', str(path),
                            str(ROOT / 'tests/test_lifecycle.cpp'), '-l:' + LIBRARY,
                            '-o', str(binary)], check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=5)

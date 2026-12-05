"""Run production WheelControl against explicit hypothetical plants, never hardware."""
from pathlib import Path
import subprocess
import sys
import unittest


class LowSpeedControlTest(unittest.TestCase):
    def test_quantized_deadband_response_and_safety_guards(self):
        root=Path(__file__).resolve().parents[1]
        build=root/".pio"/"motor-diag-tests"
        build.mkdir(parents=True,exist_ok=True)
        binary=build/("low_speed_control.exe" if sys.platform=="win32" else "low_speed_control")
        subprocess.run(["g++","-std=c++11","-Wall","-Wextra","-Werror",
                        "-I",str(root/"include"),str(root/"tests/test_low_speed_control.cpp"),
                        "-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)


if __name__=="__main__":unittest.main()

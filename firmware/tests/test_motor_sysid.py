import contextlib
import csv
from importlib.util import find_spec
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from motor_calibrate import LONG_COVERAGE_FIELDS, PROFILE_FIELDS
import motor_calibrate as calibration
from motor_sysid import capture_point, fit_side, main as analyze


class MotorSysIdTest(unittest.TestCase):
    @unittest.skipUnless(find_spec("matplotlib"), "Matplotlib is needed for the SysId chart")
    def test_calibration_exports_are_discovered_and_analyzed(self):
        enc = Mock(latest=(1, 1, 0, 0, 1))
        pid = ["0"] * 13
        pid[6] = pid[12] = "90"
        stat = ["0"] * 19
        stat[6] = stat[10] = "-1"
        with tempfile.TemporaryDirectory() as directory, contextlib.redirect_stdout(io.StringIO()), \
                patch.object(calibration, "preflight", return_value=pid), \
                patch.object(calibration, "arm"), patch.object(calibration, "encoder_ready"), \
                patch.object(calibration, "verify_stop", return_value=[""] * 11 + ["NONE"]), \
                patch.object(calibration.time, "sleep"):
            root = Path(directory)
            captures = root / "captures"
            def capture(right,pwm,speed,hold_ms):
                start_pwm = 60 if right else 50
                end=200+hold_ms
                frames = [["ACTIVE", "START", 200, 200, start_pwm, 35, 12, 50, .05, .04,
                           12.1, "NONE", 0, 0, 200, 150, 200, 0, 0]]
                for age in range(250,end+1,50):
                    done=age==end
                    raw=(.20 if done else .13 if age<=2200 else speed) if hold_ms==3000 else speed
                    frames.append(["DONE" if done else "ACTIVE", "HOLD", age, age - 200,
                                   pwm, age, 18, 50, raw, raw, 12.1, "NONE", int(done),
                                   0, 200, age - 50, age, 202, end-25])
                link = Mock()
                replies = iter([["IDLE"] * 19, *frames])
                link.query.side_effect = lambda name, timeout: (
                    stat if name == "STAT" else [name, "1", *map(str, next(replies))]
                )
                self.assertEqual(calibration.profile_session(link,enc,captures,pwm,right=right,long_hold=True,
                                                             sysid="sustain",hold_ms=hold_ms),0)
                if hold_ms==3000:
                    link.send.assert_called_once_with("BENCH","R" if right else "L",start_pwm,3325,"SYSID_HOLD_3S",pwm)

            for right in (False, True):
                for pwm, speed in ((31, .06), (35, .08), (39, .10)):
                    for _ in range(3):
                        capture(right,pwm,speed,1500)
            holds = sorted(captures.glob("*_long_HOLD_*.csv"))
            self.assertEqual(len(holds), 18)
            legacy = holds[0].with_name(holds[0].name.replace("_long_", "_", 1))
            holds[0].rename(legacy)
            capture(False,33,.08,3000)
            capture(True,36,.09,3000)
            output = root / "report"
            with patch.object(sys, "argv", ["motor_sysid", str(captures), "--output", str(output)]):
                self.assertEqual(analyze(), 0)
            with (output / "points.csv").open(newline="", encoding="utf-8") as file:
                points = list(csv.DictReader(file))
            self.assertEqual({p["file"] for p in points}, {legacy.name, *(p.name for p in holds[1:])})
            fits = json.loads((output / "fit.json").read_text(encoding="utf-8"))
            for side in ("left", "right"):
                self.assertEqual(fits[side]["result"], "FIT_CANDIDATE")
                self.assertEqual(fits[side]["eligible_levels"], 3)
            self.assertTrue((output / "pwm_velocity.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))
            output=root/"report_3s"
            with patch.object(sys,"argv",["motor_sysid",str(captures),"--hold-ms","3000","--output",str(output)]), \
                    patch("motor_sysid.fit_side",side_effect=AssertionError("3 s analysis must not fit")):
                self.assertEqual(analyze(),0)
            with (output/"points.csv").open(newline="",encoding="utf-8") as file:
                points=list(csv.DictReader(file))
            self.assertEqual(len(points),2)
            self.assertTrue(all(p["hold_ms"]=="3000" and p["covered_ms"]=="950" for p in points))
            self.assertEqual({float(p["mean_mps"]) for p in points},{.08,.09})
            self.assertTrue((output/"summary.json").is_file() and (output/"pwm_velocity.png").is_file())
            self.assertFalse((output/"fit.json").exists())

    def test_intercept_requires_repeatable_multilevel_data(self):
        # Synthetic data only. These are deliberately not robot coefficients.
        points = [dict(mode="sustain", pwm=pwm, mean_mps=speed, result="PASS", vin_min=12,
                       vin_max=12.1) for pwm,speed in ((31,.06),(35,.08),(39,.10)) for _ in range(3)]
        self.assertEqual(fit_side(points[:3])["result"], "INCONCLUSIVE")
        self.assertEqual(fit_side(points[:-1])["result"], "INCONCLUSIVE")
        fit = fit_side(points)
        self.assertEqual(fit["result"], "FIT_CANDIDATE")
        self.assertAlmostEqual(fit["kS_pwm"], 19)
        self.assertAlmostEqual(fit["kV_pwm_per_mps"], 200)
        points[-1]["vin_max"] = 12.4
        self.assertEqual(fit_side(points)["result"], "INCONCLUSIVE")

    def test_capture_rejects_bad_stop_and_requires_coverage(self):
        fields = (*PROFILE_FIELDS, *LONG_COVERAGE_FIELDS, "event", "stop_command", "driver_ack", "mechanical_stop")
        for outcome in ("PASS", "gap", "stop"):
            with self.subTest(outcome=outcome), tempfile.TemporaryDirectory() as directory:
                path = Path(directory)/"capture.csv"
                with path.open("w", newline="") as file:
                    writer = csv.DictWriter(file, fieldnames=fields)
                    writer.writeheader()
                    for age in range(250,1701,50):
                        row = dict(host_s=age*.001, phase="HOLD", elapsed_ms=age, phase_ms=age-200, pwm_command=35,
                                   ticks=age, delta=20, dt_ms=50, raw_mps=.08717, filtered_mps=.08717, vin=12.1,
                                   state="ACTIVE", fault="NONE", estop=0, i2c=0, hold_start_ms=200,
                                   sample_from_ms=age-50, sample_at_ms=age, coverage_from_ms=1251 if outcome=="gap" else 200,
                                   coverage_until_ms=1675, event="sample", stop_command=0, driver_ack=0, mechanical_stop=0)
                        writer.writerow(row)
                    writer.writerow(dict(row, state="DONE", estop=1, event="STOP", stop_command=1, driver_ack=1,
                                         mechanical_stop=int(outcome!="stop")))
                point = capture_point(path, "left", "sustain", 50, 35, "HOLD")
                self.assertEqual(point["result"], {"PASS":"PASS", "gap":"INCONCLUSIVE", "stop":"FAIL"}[outcome])

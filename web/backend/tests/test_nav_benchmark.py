from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from app.main import app
from app.services import nav_benchmark


class TestNavBenchmarkReport(unittest.TestCase):
    def test_post_list_download_and_path_traversal_guard(self):
        client = TestClient(app)
        rows = [
            {"station": "DE_DO_1", "stage": "Thuận 4 kệ (1/3)", "state": "SUCCEEDED", "target_x": 1.74, "target_y": -0.28, "actual_x": 1.731, "actual_y": -0.274, "dx_cm": -0.9, "dy_cm": 0.6, "err_cm": 1.1, "time_s": 15.23, "recoveries": 0},
            {"station": "HOME", "stage": "Thuận 4 kệ (1/3)", "state": "SUCCEEDED", "target_x": 0.0, "target_y": 0.0, "actual_x": 0.044, "actual_y": -0.013, "dx_cm": 4.4, "dy_cm": -1.3, "err_cm": 4.6, "time_s": 31.65, "recoveries": 1},
            {"station": "DE_DO_2", "stage": "Ngược 4 kệ (1/3)", "state": "SUCCEEDED", "target_x": 1.06, "target_y": 0.66, "actual_x": 1.09, "actual_y": 0.62, "dx_cm": 3.0, "dy_cm": -4.0, "err_cm": 5.0, "time_s": 18.40, "recoveries": 0},
            {"station": "HOME", "stage": "Ngược 4 kệ (1/3)", "state": "SUCCEEDED", "target_x": 0.0, "target_y": 0.0, "actual_x": 0.019, "actual_y": 0.004, "dx_cm": 1.9, "dy_cm": 0.4, "err_cm": 1.9, "time_s": 22.10, "recoveries": 0},
        ]

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            with patch.object(nav_benchmark, "DEFAULT_BENCHMARK_DIR", tmp_dir):
                resp = client.post(
                    "/api/ros/navigation/benchmark-report",
                    json={
                        "route_id": "SUITE_ALL_X3",
                        "route_label": "TỔNG HỢP 6 VÒNG × 3 LẦN",
                        "outcome": "COMPLETED",
                        "tolerance_cm": 6.0,
                        "rows": rows,
                    },
                )
                self.assertEqual(resp.status_code, 200, resp.text)
                body = resp.json()
                run_id = body["run_id"]
                self.assertEqual(body["overall"]["total_legs"], 4)
                self.assertEqual(body["overall"]["succeeded"], 4)
                self.assertEqual(body["overall"]["success_rate_pct"], 100.0)
                self.assertEqual(body["overall"]["total_recoveries"], 1)
                self.assertAlmostEqual(body["overall"]["mean_err_cm"], 3.15, places=2)
                self.assertEqual(len(body["by_station"]), 3)
                self.assertEqual(len(body["by_stage"]), 2)

                list_resp = client.get("/api/ros/navigation/benchmark-reports")
                self.assertEqual(list_resp.status_code, 200)
                self.assertEqual(list_resp.json()["reports"][0]["run_id"], run_id)

                png_resp = client.get(f"/api/ros/navigation/benchmark-reports/{run_id}/chart.png")
                self.assertEqual(png_resp.status_code, 200)
                self.assertEqual(png_resp.headers["content-type"], "image/png")
                self.assertTrue(png_resp.content.startswith(b"\x89PNG\r\n\x1a\n"))

                csv_resp = client.get(f"/api/ros/navigation/benchmark-reports/{run_id}/arrivals.csv")
                self.assertEqual(csv_resp.status_code, 200)
                self.assertIn("Station,Stage,State", csv_resp.text)
                self.assertIn("DE_DO_1", csv_resp.text)

                bad_resp = client.get("/api/ros/navigation/benchmark-reports/..bad../chart.png")
                self.assertEqual(bad_resp.status_code, 400)


if __name__ == "__main__":
    unittest.main()


def test_failed_leg_is_excluded_from_accuracy_but_counted():
    from app.services.nav_benchmark import _group_stats

    rows = [
        {"state": "SUCCEEDED", "err_cm": 2.0, "time_s": 10.0, "recoveries": 0},
        {"state": "SUCCEEDED", "err_cm": 4.0, "time_s": 12.0, "recoveries": 1},
        {"state": "FAILED", "err_cm": 149.8, "time_s": 8.9, "recoveries": 12},
    ]
    s = _group_stats(rows, 6.0)
    assert (s["total_legs"], s["succeeded"], s["failed"]) == (3, 2, 1)
    assert s["mean_err_cm"] == 3.0 and s["max_err_cm"] == 4.0
    assert s["std_err_cm"] == 1.41  # sample std (n-1)
    assert s["within_tolerance_pct"] == 100.0
    assert s["mean_time_s"] == 11.0 and s["total_time_s"] == 30.9
    assert s["total_recoveries"] == 13


def test_same_second_reports_get_distinct_run_ids(tmp_path, monkeypatch):
    import app.services.nav_benchmark as nb

    rows = [{"station": "HOME", "state": "SUCCEEDED", "err_cm": 1.0, "time_s": 5.0, "recoveries": 0}]
    monkeypatch.setattr(nb, "render_benchmark_chart", lambda *a, **k: None)
    payload = {"rows": rows, "route_id": "T"}
    a = nb.save_benchmark_report(payload, base_dir=tmp_path)
    b = nb.save_benchmark_report(payload, base_dir=tmp_path)
    assert a["run_id"] != b["run_id"]

from pathlib import Path
import csv
import json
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
                # Unified +07:00 timezone and non-null git_sha
                self.assertTrue(body["created_at"].endswith("+07:00"))
                self.assertTrue(body["ended_at"].endswith("+07:00"))
                self.assertIsNotNone(body["run_config"]["git_sha"])
                self.assertNotEqual(body["run_config"]["git_sha"], "")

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
                self.assertIn("MapOdom_BaseJump_cm", csv_resp.text)
                self.assertIn("Recovery_Reasons", csv_resp.text)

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
    assert s["std_err_cm"] == 1.41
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


def _measured_row(**extra):
    row = {
        "station": "DE_DO_2", "stage": "Thuận (1/3)", "state": "SUCCEEDED",
        "target_x": 1.06, "target_y": 0.66, "actual_x": 1.101, "actual_y": 0.66,
        "dx_cm": 4.1, "dy_cm": 0.0, "err_cm": 4.1, "time_s": 12.5, "recoveries": 1,
        "wall_time": "2026-12-09T15:15:01.123Z", "ros_stamp": 1765293301.123,
        "target_yaw": 1.571, "succ_x": 1.08, "succ_y": 0.66, "succ_yaw": 1.5,
        "succ_err_cm": 2.0, "succ_v": 0.16, "settled_x": 1.101, "settled_y": 0.66,
        "settled_yaw": 1.52, "settled_err_cm": 4.1, "settle_s": 0.85, "settle_timeout": False,
        "map_odom_tf_jump_cm": 18.2, "map_odom_tf_jump_deg": 6.5, "map_odom_tf_drift_2s_cm": 12.1,
        "map_odom_base_jump_cm": 0.4, "map_odom_base_jump_deg": 6.5, "map_odom_base_drift_2s_cm": 1.2,
        "odom_travel_cm": 2.1, "decomp_residual_cm": 0.01,
        "recovery_reasons": "behaviors=[backup(1)]; last_err=controller_server: collision ahead",
        "pose_source": "settled",
    }
    row.update(extra)
    return row


def test_csv_has_new_columns_normalizes_tz_and_gates_yaw_error(tmp_path, monkeypatch):
    import app.services.nav_benchmark as nb

    monkeypatch.setattr(nb, "render_benchmark_chart", lambda *a, **k: None)
    run_config = {
        "SLAM_MODE": "localization", "USE_EKF": "0", "SLIP_AWARE": "1",
        "AUTO_RELOC": "0", "git_sha": None,
        "config_sha256": {"nav2_real.yaml": "f00"},
    }
    saved = nb.save_benchmark_report(
        {
            "rows": [
                _measured_row(),
                _measured_row(state="FAILED", pose_source="fallback", settle_timeout=None, settled_x=None),
            ],
            "route_id": "SUITE_ALL_X3",
            "started_at": "2026-12-09T15:14:37Z",
            "ended_at": "2026-12-09T15:33:00Z",
            "run_config": run_config,
        },
        base_dir=tmp_path,
    )
    assert saved["run_id"].startswith("nav_20261209_221437_SUITE_ALL_X3")
    summary = json.loads((tmp_path / saved["run_id"] / "summary.json").read_text(encoding="utf-8"))
    assert summary["started_at"] == "2026-12-09T22:14:37+07:00"
    assert summary["ended_at"] == "2026-12-09T22:33:00+07:00"
    assert summary["created_at"].endswith("+07:00")
    assert summary["run_config"]["git_sha"] not in (None, "", "unknown")
    assert isinstance(summary["run_config"]["git_dirty"], bool)
    assert summary["run_config"]["slip_aware_effective"] is False
    assert summary["run_config"]["config_label"] == "A_baseline"
    assert any("SLIP_AWARE=1" in w for w in summary["run_config"]["config_warnings"])
    assert summary["run_config"]["yaw_controlled"] is False
    assert summary["run_config"]["nav2_params"]["xy_goal_tolerance"] == 0.06
    assert summary["run_config"]["slam_params"]["mode"] == "localization"
    # Yaw is not controlled -> yaw error stats must be None
    assert summary["overall"]["mean_yaw_err_deg"] is None
    assert summary["overall"]["mean_base_jump_cm"] == 0.4

    csv_path = tmp_path / saved["run_id"] / "arrivals.csv"
    with csv_path.open(encoding="utf-8", newline="") as f:
        header = next(csv.reader(f))
    assert header[:13] == nb.LEGACY_COLUMNS
    assert header[13:] == [c for c, _k, _d in nb.MEASUREMENT_COLUMNS]
    # GT_* keep their position; P0 TF-timing columns are appended after them.
    assert header[-6:] == ["GT_X", "GT_Y", "MapOdom_Stamp_s", "MapOdom_Stamp_Lead_s",
                           "MapOdom_LastCorr_Age_s", "TF_Pose_Source"]

    rows = nb.load_rows_from_csv(csv_path)
    assert rows[0]["wall_time"] == "2026-12-09T22:15:01.123+07:00"
    assert rows[0]["yaw_controlled"] is False
    assert rows[0]["settled_yaw_err_deg"] is None  # blank when yaw_controlled=False
    assert rows[0]["settle_yaw_change_deg"] is not None
    assert rows[0]["map_odom_tf_jump_cm"] == 18.2
    assert rows[0]["map_odom_base_jump_cm"] == 0.4
    assert rows[0]["odom_travel_cm"] == 2.1
    assert rows[0]["decomp_residual_cm"] == 0.01
    assert rows[0]["recovery_reasons"].startswith("behaviors=[backup(1)]")


def test_yaw_error_computed_when_yaw_controlled_true(tmp_path, monkeypatch):
    import app.services.nav_benchmark as nb

    monkeypatch.setattr(nb, "render_benchmark_chart", lambda *a, **k: None)
    saved = nb.save_benchmark_report(
        {
            "rows": [_measured_row(target_yaw=0.0, settled_yaw=0.17453292519943295)],  # 10 deg
            "route_id": "YAW_ON",
            "run_config": {
                "USE_EKF": "1",
                "SLIP_AWARE": "0",
                "AUTO_RELOC": "0",
                "yaw_goal_tolerance": 0.20,
                "nav2_params": {"yaw_goal_tolerance": 0.20},
            },
        },
        base_dir=tmp_path,
    )
    assert saved["run_config"]["yaw_controlled"] is True
    assert saved["run_config"]["config_label"] == "B_ekf"
    assert saved["overall"]["mean_yaw_err_deg"] == 10.0


def test_run_id_uses_start_time(tmp_path, monkeypatch):
    import app.services.nav_benchmark as nb

    monkeypatch.setattr(nb, "render_benchmark_chart", lambda *a, **k: None)
    saved = nb.save_benchmark_report(
        {"rows": [_measured_row()], "route_id": "T", "started_at": "2026-12-09T22:14:37"},
        base_dir=tmp_path,
    )
    assert saved["run_id"].startswith("nav_20261209_221437_T")


def test_old_csv_without_measurement_columns_still_loads(tmp_path):
    from app.services.nav_benchmark import load_rows_from_csv

    old = tmp_path / "old_arrivals.csv"
    old.write_text(
        "Station,State,Target_X,Target_Y,Actual_X,Actual_Y,dX_cm,dY_cm,Err_cm,Time_s,Recoveries\n"
        "DE_DO_2,SUCCEEDED,1.060,0.660,1.064,0.636,0.4,-2.4,2.4,9.73,0\n",
        encoding="utf-8",
    )
    rows = load_rows_from_csv(old)
    assert rows[0]["err_cm"] == 2.4 and rows[0]["recoveries"] == 0
    assert rows[0]["settled_err_cm"] is None and rows[0]["pose_source"] is None
    assert rows[0]["map_odom_base_jump_cm"] is None and rows[0]["recovery_reasons"] is None


def test_legacy_and_v2_arrivals_csv_schema_roundtrip(tmp_path):
    """Always-running synthetic test covering legacy & v2 CSV schemas (independent of local logs/)."""
    from app.services.nav_benchmark import compute_benchmark_metrics, load_rows_from_csv

    legacy_csv = tmp_path / "legacy_arrivals.csv"
    legacy_csv.write_text(
        "Index,Station,Stage,State,Target_X,Target_Y,Actual_X,Actual_Y,dX_cm,dY_cm,Err_cm,Time_s,Recoveries\n"
        "1,DE_DO_2,Thuận 4 kệ (1/3),SUCCEEDED,0.990,0.690,1.002,0.681,1.2,-0.9,1.5,10.5,0\n"
        "2,DE_DO_1,Thuận 4 kệ (1/3),SUCCEEDED,1.780,-0.120,1.795,-0.105,1.5,1.5,2.1,11.2,1\n",
        encoding="utf-8",
    )
    rows_old = load_rows_from_csv(legacy_csv)
    assert len(rows_old) == 2
    assert rows_old[0]["station"] == "DE_DO_2"
    assert rows_old[0]["map_odom_tf_jump_cm"] is None
    assert rows_old[0]["map_odom_base_jump_cm"] is None
    assert compute_benchmark_metrics(rows_old)["overall"]["total_legs"] == 2

    v2_csv = tmp_path / "v2_arrivals.csv"
    v2_csv.write_text(
        "Index,Station,Stage,State,Target_X,Target_Y,Actual_X,Actual_Y,dX_cm,dY_cm,Err_cm,Time_s,Recoveries,"
        "MapOdom_Jump_cm,MapOdom_Jump_deg,MapOdom_Drift_2s_cm\n"
        "1,DE_DO_2,Thuận 4 kệ (1/3),SUCCEEDED,0.990,0.690,1.000,0.680,1.0,-1.0,1.41,10.0,0,14.03,5.59,9.31\n",
        encoding="utf-8",
    )
    rows_v2 = load_rows_from_csv(v2_csv)
    assert len(rows_v2) == 1
    assert rows_v2[0]["map_odom_tf_jump_cm"] == 14.03
    assert rows_v2[0]["map_odom_tf_jump_deg"] == 5.59
    assert rows_v2[0]["map_odom_tf_drift_2s_cm"] == 9.31
    assert rows_v2[0]["map_odom_base_jump_cm"] is None
    assert rows_v2[0]["odom_travel_cm"] is None
    assert rows_v2[0]["recovery_reasons"] is None
    assert compute_benchmark_metrics(rows_v2)["overall"]["succeeded"] == 1


def test_real_saved_csvs_221437_and_235002_load_cleanly():
    import pytest
    from app.services.nav_benchmark import REPO_ROOT, compute_benchmark_metrics, load_rows_from_csv

    csv_221437 = REPO_ROOT / "logs" / "benchmarks" / "nav_20261209_221437_SUITE_ALL_X3" / "arrivals.csv"
    csv_235002 = REPO_ROOT / "logs" / "benchmarks" / "nav_20261209_235002_SUITE_ALL_X3" / "arrivals.csv"

    if not (csv_221437.is_file() and csv_235002.is_file()):
        pytest.skip("Optional local Dec-09 benchmark logs are excluded via .gitignore in clean clones")

    rows_old = load_rows_from_csv(csv_221437)
    assert len(rows_old) == 78
    assert rows_old[0]["station"] == "DE_DO_2"
    assert rows_old[0]["map_odom_tf_jump_cm"] is None
    assert rows_old[0]["map_odom_base_jump_cm"] is None
    assert compute_benchmark_metrics(rows_old)["overall"]["total_legs"] == 78

    rows_v2 = load_rows_from_csv(csv_235002)
    assert len(rows_v2) == 78
    # Row index 5 in nav_20261209_235002 had MapOdom_Jump_cm=14.03, MapOdom_Jump_deg=5.59, MapOdom_Drift_2s_cm=9.31
    assert rows_v2[4]["map_odom_tf_jump_cm"] == 14.03
    assert rows_v2[4]["map_odom_tf_jump_deg"] == 5.59
    assert rows_v2[4]["map_odom_tf_drift_2s_cm"] == 9.31
    assert rows_v2[4]["map_odom_base_jump_cm"] is None
    assert rows_v2[4]["odom_travel_cm"] is None
    assert rows_v2[4]["recovery_reasons"] is None
    assert compute_benchmark_metrics(rows_v2)["overall"]["succeeded"] == 78


def test_status_update_keeps_arrival_payload():
    from app.services.navigation import NavigationState
    from app.schemas.ros import NavigationStatusUpdate

    body = NavigationStatusUpdate(command_id=1, state="SUCCEEDED",
                                  arrival={"succ": {"pose": {"x": 1.0, "y": 0.0, "yaw": 0.0}}})
    assert body.model_dump()["arrival"]["succ"]["pose"]["x"] == 1.0
    assert "arrival" in NavigationState()._status


def test_p0_tf_timing_columns_round_trip(tmp_path, monkeypatch):
    import app.services.nav_benchmark as nb

    monkeypatch.setattr(nb, "render_benchmark_chart", lambda *a, **k: None)
    row = _measured_row(map_odom_stamp_s=1765303296.4712, map_odom_stamp_lead_s=0.4987,
                        last_map_odom_corr_age_s=0.31, tf_pose_source="composed")
    saved = nb.save_benchmark_report({"rows": [row], "route_id": "P0"}, base_dir=tmp_path)
    rows = nb.load_rows_from_csv(tmp_path / saved["run_id"] / "arrivals.csv")
    assert rows[0]["map_odom_stamp_s"] == 1765303296.471
    assert rows[0]["map_odom_stamp_lead_s"] == 0.499
    assert rows[0]["last_map_odom_corr_age_s"] == 0.31
    assert rows[0]["tf_pose_source"] == "composed"


def test_csv_written_before_p0_loads_with_empty_tf_timing(tmp_path):
    from app.services.nav_benchmark import LEGACY_COLUMNS, load_rows_from_csv

    old = tmp_path / "pre_p0.csv"
    header = LEGACY_COLUMNS + ["Wall_Time", "Settled_Err_cm", "Decomp_Residual_cm", "Pose_Source", "GT_X", "GT_Y"]
    old.write_text(",".join(header) + "\n"
                   + "1,HOME,S,SUCCEEDED,0,0,0.01,0.02,1,2,2.2,12.0,0,2026-12-10T03:06:54+07:00,2.2,5.54,settled,,\n",
                   encoding="utf-8")
    rows = load_rows_from_csv(old)
    assert rows[0]["decomp_residual_cm"] == 5.54
    assert rows[0]["map_odom_stamp_lead_s"] is None
    assert rows[0]["tf_pose_source"] is None

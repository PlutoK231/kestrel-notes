"""
T6b tests (no simulator): the detection-to-report path on saved T4 camera frames, the GCS
side of a report, the GPU check, and the post-run scorer. Run: python3 -m pytest mission/tests
"""

import csv
import os
import threading
import types

import cv2
import numpy as np

from analysis.t6b_score import score
from mission.agents.flight import MissionSurveyor
from mission.agents.ground import MissionGcs
from mission.detect import Confirmer, find_markers, make_aruco_detector
from mission.run import check_gpu, gpu_renderer
from mission.tests.t6_config import load_t6_config
from mission.settings import REPO_ROOT, load_config

CFG = load_t6_config()   # T7r2: the T6-era values (mission/tests/t6_config.py)
FRAMES = os.path.join(REPO_ROOT, "mission/tests/fixtures/t4_frames")


def t4_frame(name):
    """A saved T4 report frame (320 x 240), scaled back to the camera's 640 x 480."""
    img = cv2.imread(os.path.join(FRAMES, name))
    return cv2.resize(img, (640, 480), interpolation=cv2.INTER_LINEAR)


class Log:
    """Records rows and events instead of writing files."""
    def __init__(self):
        self.rows, self.events, self.images = [], [], {}

    def row(self, table, **v):
        self.rows.append((table, v))

    def event(self, t, kind, **v):
        self.events.append((kind, v))

    def poi(self, now, **v):
        self.rows.append(("pois", v))

    def save_image(self, name, data):
        self.images[name] = data


def fake_surveyor(now):
    """A MissionSurveyor with only what the report path needs (no radio, no autopilot)."""
    s = MissionSurveyor.__new__(MissionSurveyor)
    s.name, s.cfg, s.acfg, s.log = "ardupilot_iris_gimbal_3", CFG, CFG["agents"], Log()
    s.reported, s.pending, s.report_lock = set(), {}, threading.Lock()
    s.report_counts = {"confirmed": 0, "reports": 0, "skipped_already_reported": 0,
                       "skipped_already_pending": 0, "sends": 0}
    s.drone = types.SimpleNamespace(clock_offset_s=1.5, gps_time_now=lambda: 1e9,
                                    telemetry=lambda: types.SimpleNamespace(x=0.0, y=0.0, z=20.0))
    d = CFG["detect"]
    s.detector = types.SimpleNamespace(confirmer=Confirmer(d["confirm_frames"], d["confirm_window_s"],
                                                           d["sighting_gap_s"]), clock_offset=0.06)
    s.clock = lambda: now[0]
    s.sent = []
    s.send_report = lambda payload, size: s.sent.append((payload, size)) or len(s.sent)
    return s


def confirm_from_frames(s, img, mid_expected):
    """Feed the same frame 3 times (0.1 s apart) through the real detector and Confirmer, as
    CameraDetector._on_image does; return what on_confirmed was called with."""
    aruco = make_aruco_detector(CFG["detect"])
    found = find_markers(aruco, img)
    assert [m[0] for m in found] == [mid_expected]
    mid, u, v = found[0]
    for k in range(3):
        sighting = s.detector.confirmer.add(mid, 100.0 + 0.1 * k, 10.0 + k * 0.1, -20.0, (u, v, 0.0, 20.0))
    assert sighting is not None                       # the 3rd frame confirms
    s.on_confirmed(sighting, img, u, v)
    return sighting


def test_t4_frame_becomes_a_report_with_both_images():
    now = [200.0]
    s = fake_surveyor(now)
    confirm_from_frames(s, t4_frame("id4_frame320.jpg"), 4)
    payload = s.pending[4][0]
    crop = cv2.imdecode(np.frombuffer(payload["crop"], np.uint8), cv2.IMREAD_COLOR)
    frame = cv2.imdecode(np.frombuffer(payload["frame"], np.uint8), cv2.IMREAD_COLOR)
    assert crop.shape[:2] == (128, 128) and frame.shape[:2] == (240, 320)
    assert abs(payload["x"] - 10.1) < 1e-9 and payload["y"] == -20.0     # mean of the 3 frames
    # Times on the common clock: camera time - camera offset (0.06) - drone offset (1.5).
    assert abs(payload["detect_t"] - (100.0 - 1.56)) < 1e-9
    assert abs(payload["confirm_t"] - (100.2 - 1.56)) < 1e-9
    assert ("detections", ) == (s.log.rows[0][0], ) and s.log.rows[0][1]["action"] == "report"


def test_report_is_resent_until_listed_then_dropped():
    now = [200.0]
    s = fake_surveyor(now)
    confirm_from_frames(s, t4_frame("id8_frame320.jpg"), 8)
    s.resend_reports(now[0])
    assert len(s.sent) == 1
    payload, size = s.sent[0]
    assert size == CFG["radio"]["size_bytes"]["POI_REPORT_FIELDS"] + len(payload["crop"]) + len(payload["frame"])
    now[0] += 1.0
    s.resend_reports(now[0])
    assert len(s.sent) == 1                                   # not before report_resend_s
    now[0] += CFG["agents"]["report_resend_s"]
    s.resend_reports(now[0])
    assert len(s.sent) == 2                                   # re-sent
    s.reported = {8}                                          # the GCS's list now has it
    now[0] += 10
    s.resend_reports(now[0])
    assert len(s.sent) == 2 and not s.pending


def test_id_already_on_the_gcs_list_is_not_reported_again():
    s = fake_surveyor([0.0])
    s.reported = {4}
    confirm_from_frames(s, t4_frame("id4_frame320.jpg"), 4)
    assert not s.pending and s.report_counts["skipped_already_reported"] == 1


def test_gcs_saves_both_images_and_times_from_confirmation():
    g = MissionGcs.__new__(MissionGcs)
    g.name, g.log, g.reports, g.poi_rows, g.repeats = "GCS", Log(), {}, [], 0
    s = fake_surveyor([0.0])
    confirm_from_frames(s, t4_frame("id4_frame320.jpg"), 4)
    payload = s.pending[4][0]
    msg = types.SimpleNamespace(payload=payload, msg_id=7)
    g.receive_report(msg, payload["confirm_t"] + 1.25)
    assert set(g.log.images) == {"report_4_crop.jpg", "report_4_frame.jpg"}
    row = [r for t, r in g.log.rows if t == "pois"][0]
    assert abs(row["latency_from_confirm_s"] - 1.25) < 1e-9 and row["n_images"] == 2
    g.receive_report(msg, payload["confirm_t"] + 4)          # a repeat is not stored again
    assert g.repeats == 1 and len(g.poi_rows) == 1


def test_gpu_check(tmp_path):
    log = tmp_path / "ogre2.log"
    gcfg = {"required": True, "render_log": str(log), "must_contain": "NVIDIA"}
    assert not check_gpu(gcfg)[0]                             # no log yet: refuse
    log.write_text("x\nGL_RENDERER = llvmpipe (LLVM 15.0.7, 256 bits)\n")
    assert not check_gpu(gcfg)[0]
    log.write_text("GL_VENDOR = NVIDIA Corporation\nGL_RENDERER = Tesla T4/PCIe/SSE2\n")
    assert gpu_renderer(str(log)) == "Tesla T4/PCIe/SSE2"
    assert check_gpu(gcfg)[0]                                 # T4: the vendor line names NVIDIA
    log.write_text("GL_VENDOR = Mesa\nGL_RENDERER = Tesla T4/PCIe/SSE2\n")
    assert not check_gpu(gcfg)[0]                             # neither line names NVIDIA
    log.write_text("GL_VENDOR = NVIDIA Corporation\nGL_RENDERER = llvmpipe (LLVM 15)\n")
    assert not check_gpu(gcfg)[0]                             # software renderer: refuse
    log.write_text("GL_RENDERER = NVIDIA L4/PCIe/SSE2\n")
    assert check_gpu(gcfg)[0]


# ----- scorer -----------------------------------------------------------------------------
def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def test_scorer(tmp_path):
    """One surveyor sweeps x = 0 from y = -100 to +100 at 10 m/s (t = 0..20 s, 1 Hz rows).
    Footprint at 20 m: about 62 m wide. Kit time = common time + 5 s."""
    tele = [{"t_common_s": t, "drone": "s0", "role": "surveyor", "state": "sweeping", "x": 0.0,
             "y": -100.0 + 10 * t, "z": 20.0, "heading_deg": 0.0} for t in range(21)]
    write_csv(tmp_path / "telemetry.csv", tele)
    write_csv(tmp_path / "pois.csv", [
        {"report_id": 1, "est_x": 0.5, "est_y": 0.0, "receive_time_s": 12.0, "drone": "s0", "latency_s": 2.0,
         "latency_from_confirm_s": 1.5, "n_images": 2, "image_bytes": 15000},
        {"report_id": 33, "est_x": 0.0, "est_y": 0.0, "receive_time_s": 13.0, "drone": "s0", "latency_s": 2.0,
         "latency_from_confirm_s": 11.0, "n_images": 1, "image_bytes": 9000}])
    write_csv(tmp_path / "sightings.csv", [
        {"marker_id": 5, "start_t": 3.0, "end_t": 3.2, "n_frames": 2, "confirmed": 0, "est_x": 0, "est_y": 0}])

    def roi(mid, x, y, appear_common):
        return {"marker": {"aruco_id": mid, "enu": [x, y, 0]}, "appear_s": appear_common + 5.0}
    gt = {"rois": [roi(1, 0, 0, -50),        # covered, reported, 0.5 m off
                   roi(2, 10, 50, 0),        # covered, never seen: tree
                   roi(3, 0, -90, 5),        # appeared after the line passed: too late
                   roi(4, 30, 0, 0),         # only partly in view (strip edge 31 m)
                   roi(5, -10, -60, 0),      # seen 2 frames, not confirmed
                   roi(6, 0, 50, 100)]}      # appeared after the sweep
    out = score(str(tmp_path), gt, 5.0)
    by = {r["id"]: r for r in out["markers"]}
    assert by[1]["reported"] and by[1]["covered"] and by[1]["position_error_m"] == 0.5
    assert by[1]["appear_to_reported_s"] == 62.0
    assert by[2]["miss_reason"] == "tree"
    assert by[3]["miss_reason"] == "appeared too late"
    assert by[4]["miss_reason"] == "edge of the strip"
    assert by[5]["miss_reason"] == "not confirmed"
    assert by[6]["miss_reason"] == "appeared after the sweep" and not by[6]["appeared_during_sweep"]
    assert out["false_reports"] == [{"id": 33, "why": "id not in the layout"}]
    assert not out["all_within_10s_of_confirmation"] and not out["all_with_both_images"]
    assert out["during_sweep"] == {"appeared": 5, "covered": 3, "reported": 1, "missed": 4}

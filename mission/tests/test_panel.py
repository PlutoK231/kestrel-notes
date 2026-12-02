"""
T5b control panel tests (SPEC 12): no simulator needed.
Run:  python3 -m pytest mission/tests

The panel is started on a free port and called over real HTTP, exactly like the page's
buttons do. The radio is a real Medium with fake drone positions.
"""

import ast
import csv
import json
import os
import urllib.error
import urllib.request

import pytest

from mission.logs import RunLog, open_table
from mission.panel.server import Panel
from mission.radio import GCS, Medium
from mission.settings import REPO_ROOT, load_config

CFG = load_config()


class FakeFleet:
    def positions_for_radio(self):
        return {"A": (0.0, 0.0, 20.0)}


class Clock:
    t = 50.0

    def __call__(self):
        return self.t


class FakeLog:
    """Collects events like logs.RunLog.event does."""
    def __init__(self):
        self.events = []

    def event(self, t, kind, **fields):
        self.events.append({"t_common_s": t, "kind": kind, **fields})

    def row(self, *a, **k):
        pass


class FakeGcs:
    def __init__(self):
        self.phase = "launch"
        self.recalls = 0

    def request_start(self):
        return False, f"the mission has already started (phase: {self.phase})"

    def request_recall(self):
        if self.phase != "sweep":
            return False, f"recall works only once the line is sweeping (phase: {self.phase})"
        self.recalls += 1
        return True, "recall requested"


@pytest.fixture
def setup(tmp_path):
    clock, log, gcs = Clock(), FakeLog(), FakeGcs()
    medium = Medium(FakeFleet(), {GCS: (0.0, 0.0, 2.0)}, CFG["radio"], 100.0, clock, log=log)
    calls = []

    def set_param(name, value):                 # spy: record, then the real set_param
        calls.append((name, value))
        medium.set_param(name, value)

    panel = Panel(CFG["panel"], lambda: {"sim_time": clock()}, set_param, gcs.request_start,
                  gcs.request_recall, str(tmp_path), clock, log)
    port = panel.start(port=0)
    yield f"http://127.0.0.1:{port}", medium, log, calls, clock, gcs, tmp_path
    panel.stop()


def post(url, body):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_panel_endpoint_calls_set_param_and_logs_it_with_sim_time(setup):
    url, medium, log, calls, clock, _gcs, _ = setup
    code, reply = post(url + "/api/radio", {"name": "ber", "value": 1e-4})
    assert code == 200 and reply["ok"]
    assert calls == [("ber", 1e-4)]                               # radio.set_param was called
    change = [e for e in log.events if e["kind"] == "panel_change"]
    assert change and change[0]["param"] == "ber" and change[0]["t_common_s"] == 50.0
    clock.t = 50.05
    medium.advance()                                              # applied at the next tick
    assert medium.params["ber"] == 1e-4
    applied = [e for e in log.events if e["kind"] == "radio_param"]
    assert applied[0]["new"] == 1e-4 and applied[0]["t_common_s"] == 50.05


@pytest.mark.parametrize("body, words", [
    ({"name": "power", "value": 1}, ["unknown radio parameter", "power", "ber"]),
    ({"name": "ber", "value": 2}, ["outside", "ber"]),
    ({"name": "extra_loss", "value": -0.1}, ["outside", "extra_loss"]),
    ({"name": "ber", "value": "lots"}, ["must be a number"]),
    ({"name": "ber", "value": True}, ["must be a number"]),
    ({"name": "ber", "value": "nan"}, ["finite"]),
    ({"value": 1}, ['"name"']),
])
def test_unknown_or_out_of_range_values_are_refused_with_a_clear_message(setup, body, words):
    url, medium, log, calls, _clock, _gcs, _ = setup
    code, reply = post(url + "/api/radio", body)
    assert code == 400 and reply["ok"] is False
    for w in words:
        assert w in reply["error"]
    assert not [e for e in log.events if e["kind"] == "panel_change"]
    assert medium._pending_params == []                          # nothing reached the radio


def test_recall_goes_to_the_gcs_and_is_refused_before_the_sweep(setup):
    url, _medium, log, _calls, _clock, gcs, _ = setup
    code, reply = post(url + "/api/recall", {})
    assert code == 409 and "sweeping" in reply["error"] and gcs.recalls == 0
    gcs.phase = "sweep"
    code, reply = post(url + "/api/recall", {})
    assert code == 200 and gcs.recalls == 1
    assert [e["accepted"] for e in log.events if e["kind"] == "panel_button"] == [False, True]


def test_images_are_served_by_name_only(setup):
    url, *_rest, tmp = setup
    (tmp / "report_1_fake.png").write_bytes(b"\x89PNG data")
    with urllib.request.urlopen(url + "/images/report_1_fake.png", timeout=5) as r:
        assert r.read() == b"\x89PNG data" and r.headers["Content-Type"] == "image/png"
    with pytest.raises(urllib.error.HTTPError):
        urllib.request.urlopen(url + "/images/..%2Fsecret", timeout=5)


def test_page_has_the_status_built_in(setup):
    url, *_ = setup
    with urllib.request.urlopen(url + "/", timeout=5) as r:
        html = r.read().decode()
    assert '"sim_time": 50.0' in html and "/*INITIAL_STATUS*/null" not in html


def _imports(path):
    tree = ast.parse(open(path).read())
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            out.update(a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            out.add(node.module)
    return out


def test_no_agent_imports_the_panel():
    """Honest autonomy (CLAUDE.md rule 12): the panel is a display; no agent (nor the
    radio, nor the flight library) may import it."""
    folders = [os.path.join(REPO_ROOT, "mission", "agents")]
    files = [os.path.join(f, n) for f in folders for n in os.listdir(f) if n.endswith(".py")]
    files += [os.path.join(REPO_ROOT, "mission", n) for n in ("radio.py", "fleet.py", "sweep.py", "planner.py")]
    assert len(files) >= 8
    for path in files:
        bad = [m for m in _imports(path) if m == "mission.panel" or m.startswith("mission.panel.")]
        assert not bad, f"{os.path.relpath(path, REPO_ROOT)} imports {bad}"


def test_packets_log_is_written_compressed_during_the_run(tmp_path):
    log = RunLog(str(tmp_path), lambda node: (None, ""))
    for i in range(3):
        log.row("packets", t_send_s=float(i), msg_id=f"m{i}", result="delivered")
    assert (tmp_path / "packets.csv.gz").exists() and not (tmp_path / "packets.csv").exists()
    log.close()
    with open_table(str(tmp_path), "packets") as f:
        rows = list(csv.DictReader(f))
    assert [r["msg_id"] for r in rows] == ["m0", "m1", "m2"]

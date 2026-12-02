"""T12 Rev 2 (D74): the landing pads. No simulator. python3 -m pytest mission/tests/test_t12_pads.py"""
import json

import pytest

from mission import pad_layout as pads
from mission.settings import repo_path

M = json.load(open(repo_path("mission/tests/fixtures/manifest_4drones_1km.json")))
CASES = [(20, 100), (20, 75), (25, 100)]


def test_shipped_layout_is_the_kits_own_grid():
    g = pads.slots((-615.0, 0.0), pads.SHIPPED)
    assert len(g) == 24
    assert g[0] == pytest.approx((-606.0, -15.0)) and g[-1] == pytest.approx((-624.0, 15.0))
    for v in M["vehicles"]:                       # the kit's own manifest agrees
        assert tuple(v["spawn"]["enu"][:2]) in [pytest.approx(p) for p in g]


def test_no_setting_is_the_shipped_layout(monkeypatch):
    monkeypatch.delenv("UAVX_PADS", raising=False)
    assert pads.layout() == pads.SHIPPED


def test_the_30_pad_layout_gives_the_most_pads_at_once():
    lay = pads.layout("pads30")
    assert lay["rows"] * lay["cols"] == 30
    assert pads.problems(M, 20, 100, lay) == [] and pads.problems(M, 25, 100, lay) == []
    assert pads.exact_at_once(lay, 24.0) == 15 and pads.exact_at_once(lay, 29.0) == 9


def test_the_low_radio_layout():
    lay = pads.layout("pads30_r75")
    assert lay["rows"] * lay["cols"] == 30 and pads.problems(M, 20, 75, lay) == []
    assert pads.exact_at_once(lay, 24.0) == 10
    assert pads.problems(M, 20, 75, pads.layout("pads30")) != []     # and pads30 says so


def test_no_layout_is_over_the_limit():
    """D77: at most 30 pads; the code refuses more, and no scenario asks for more."""
    import glob

    import yaml
    with pytest.raises(ValueError):
        pads.layout("no_such_layout")
    doc = yaml.safe_load(open(repo_path(pads.PADS_FILE)))
    assert all(L["rows"] * L["cols"] <= doc["max_pads"] for L in doc["layouts"].values())
    for f in glob.glob(repo_path("mission/scenarios/*.yaml")):
        g = (yaml.safe_load(open(f)).get("spawn") or {}).get("pads")
        assert not g or g["rows"] * g["cols"] <= doc["max_pads"], f


def test_an_oversized_layout_is_refused(monkeypatch, tmp_path):
    f = tmp_path / "pads.yaml"
    f.write_text("max_pads: 30\nlayouts: {big: {rows: 5, cols: 9, spacing_m: 12.0, apron_x_m: 15.0, apron_y_m: 0.0}}\n")
    monkeypatch.setattr(pads, "PADS_FILE", str(f))
    monkeypatch.setattr(pads, "repo_path", lambda p: p)
    with pytest.raises(ValueError, match="D77"):
        pads.layout("big")


def test_broken_layouts_are_reported():
    assert any("antenna" in p for p in pads.problems(M, 20, 75, pads.layout("pads30")))
    assert any("shipped rear row" in p for p in pads.problems(M, 20, 100, dict(pads.SHIPPED, apron_x_m=-5.0)))
    assert any("forest" in p for p in pads.problems(M, 20, 200, dict(pads.SHIPPED, apron_x_m=110.0)))


@pytest.mark.parametrize("rs,rc", CASES)
@pytest.mark.parametrize("sp", [6, 12, 24])
def test_largest_layout_keeps_the_rules(rs, rc, sp):
    lay = pads.largest(M, rs, rc, sp)
    assert lay and pads.problems(M, rs, rc, lay) == []


def test_manifest_puts_every_drone_on_its_own_pad():
    m = pads.manifest_for(30, M, pads.layout("pads30"))
    xy = [tuple(v["spawn"]["enu"][:2]) for v in m["vehicles"]]
    assert len(set(xy)) == 30 and xy == pads.grid(m, pads.layout("pads30"))
    with pytest.raises(ValueError):
        pads.manifest_for(31, M, pads.layout("pads30"))


def test_the_fixture_is_the_30_pad_layout():
    m = json.load(open(repo_path("mission/tests/fixtures/manifest_30drones_1km.json")))
    assert [tuple(v["spawn"]["enu"][:2]) for v in m["vehicles"]] == pads.grid(m, pads.layout("pads30"))

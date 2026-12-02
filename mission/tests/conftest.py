"""Test-wide settings (T11, decision T11-1).

The tests written before T11 (T3-T10) measure behaviour in the 500 m world (GCS at x = -365) with
the organisers' corridor fence of 21 Nov (D48 c strip / D55 V): their expected numbers (lanes,
relays, chain hops, fixes, timings, fence depths) were measured there. They keep running in that
world:
  * the default world for every test is the 500 m manifest, through UAVX_WORLD_MANIFEST
    (mission/world.py default_manifest; t6a_dry_run.kit_manifest);
  * load_config() with no manifest given keeps geofence.area "corridor" (D72's rectangle is the
    1 km world's) and the old heights (work 20 m; OUT / HOME 45 / 70, in-flight 47 / 74), not
    T11's `layers` section (work 30 -> 54 / 78).
The world's geometry itself is still derived from the manifest (mission/world.py), so these tests
also check that the derivation gives back the old world's numbers. T11's own tests
(test_t11_*.py) pass the 1 km manifest to load_config(manifest=...) and get the config as the
mission uses it.
"""
import os

import mission.settings as _settings

os.environ.setdefault("UAVX_WORLD_MANIFEST", "mission/tests/fixtures/manifest_4drones.json")

_load_config = _settings.load_config


def _load_config_500m(path=_settings.DEFAULT_CONFIG, manifest=None, layers=None):
    old = manifest is None
    cfg = _load_config(path, manifest, layers=(not old) if layers is None else layers)
    if old and "geofence" in cfg:
        from mission.world import apply_world, default_manifest
        cfg["geofence"]["area"] = "corridor"
        cfg = apply_world(cfg, default_manifest(cfg))       # again, with the corridor's V
    if old and "conductor" in cfg:
        # T10's columns as typed (columns_dx_from_gcs), searched with lane 0's west point
        cfg["conductor"].update(columns_auto=False, west_lane_beside_west=True,
                                workers_hold=True,      # T10 Review 2's hold rule (Review 3 item 1a: workers never hold)
                                takeoff_lead_s=5.1)     # T9's take-off lead (Review 3 item 3b: 1.8 s measured)
    if old and "mission" in cfg:
        cfg["mission"]["relays"] = "chain"                                 # T7r2's D50 chain
        cfg["mission"]["launch_stack"] = False                             # T7r2's launch (T12-2 is the 1 km world's)
        cfg["mission"].update(recall_offset=False, land_stack=False,       # T7r2's trickle and D51 landings
                              recall_at_turn=False, sortie2_align_turn=False,   # (T12-3..6 are the 1 km world's)
                              recall_climb_mps=cfg["mission"]["climb_mps"],
                              speed_ceiling_mps=10.0, recall_speed_mps=8.5,   # D48 g's 10 m/s (D74's 15 / 14
                              transit_speed_mps=None)                        # m/s are the 1 km world's)
        cfg["speed_limit_mps"] = 10.0
        cfg["mission"]["degrade"] = False                                  # T7r2 refused a plan that did not fit (T12-33 is the 1 km world's)
    if old and "planner" in cfg:
        cfg["planner"]["spacing_margin"] = cfg["planner"]["hop_margin"]   # before the 85 m rule (T11 Review 1)
    if old and "conductor" in cfg:
        cfg["conductor"]["column_alt_layer"] = "off"                       # T10's columns: one height
    if old and "swaps" in cfg:
        cfg["swaps"]["ride_scale"] = 0.7           # T9-1's ride (T11-8 made it 0.9 for the 1 km world)
    return cfg


_settings.load_config = _load_config_500m

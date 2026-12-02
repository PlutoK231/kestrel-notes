"""
settings.py - load our settings (mission/config/mission.yaml) and the
organisers' parameters (test/params.yaml).

Rule (CLAUDE.md section 3.5): R_SAFE, R_COMM and T_MAX_BATTERY are read from
test/params.yaml every time the mission starts, never typed into the code,
because the organisers change them for evaluation.
"""

import os

import yaml

# The repository's top folder (this file is mission/settings.py).
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONFIG = os.path.join(REPO_ROOT, "mission", "config", "mission.yaml")

# The organisers' parameters that our code must read at runtime.
REQUIRED_PARAMS = ("R_SAFE", "R_COMM", "T_MAX_BATTERY")


def repo_path(path):
    """Paths in mission.yaml may be relative to the repository's top folder."""
    return path if os.path.isabs(path) else os.path.join(REPO_ROOT, path)


def load_config(path=DEFAULT_CONFIG, manifest=None, layers=True):
    """Read mission.yaml and return it as a dictionary, with the world's geometry derived from
    `manifest` (T11 item 1, mission/world.py; dict or path), by default from the kit's current
    world (world.default_manifest). mission/run.py applies the simulator's real manifest again.
    layers: apply the three heights of the `layers` section (T11 item 4) over the old keys;
    False keeps the old keys (and drops the section: the T6-T10 tests' heights)."""
    with open(path) as f:
        cfg = yaml.safe_load(f)
    from mission.world import apply_layers, apply_world, default_manifest
    if layers:
        apply_layers(cfg)
    else:
        cfg.pop("layers", None)
    man = manifest if manifest is not None else default_manifest(cfg)
    return apply_world(cfg, man) if man is not None and "geofence" in cfg else cfg


def apply_entry(cfg, name=None):
    """T12 Review 5 item 2: make the config one of our named ENTRIES (mission.yaml `entries`):
    its pad layout (as UAVX_PADS), its mission.mode and its KEY=VALUE overrides. name None =
    the environment variable UAVX_ENTRY; neither = the config as it is. Returns cfg (changed in place)."""
    name = name or os.environ.get("UAVX_ENTRY")
    if not name:
        return cfg
    ent = (cfg.get("entries") or {}).get(name)
    if ent is None:
        raise SystemExit(f"--entry {name}: not in mission.yaml `entries` ({sorted(cfg.get('entries') or {})})")
    if ent.get("pads"):
        os.environ["UAVX_PADS"] = str(ent["pads"])
    if ent.get("mode"):
        cfg["mission"]["mode"] = ent["mode"]
    from mission.run import apply_overrides
    apply_overrides(cfg, list(ent.get("set") or []))
    cfg["entry"] = name
    return cfg


def load_params(path):
    """Read test/params.yaml. Stops with a clear error if a value is missing."""
    with open(repo_path(path)) as f:
        params = yaml.safe_load(f)
    missing = [k for k in REQUIRED_PARAMS if k not in params]
    if missing:
        raise ValueError(f"{path} is missing {', '.join(missing)}")
    return {k: float(params[k]) for k in REQUIRED_PARAMS}


def inflight_mode(cfg):
    """D57 is written for T9: its run-time buffer and breach handling apply to mission.mode inflight."""
    return (cfg.get("mission") or {}).get("mode") == "inflight"


def separation_stop_m(cfg):
    """D57 c: in in-flight mode a separation breach stops a run only when the pair comes closer
    than safety.stop_within_m (simulator 5 m; t9_dry_run sets dry_stop_within_m, 0 = never).
    Other modes: None = the old rule (stop at the first breach)."""
    s = cfg.get("safety") or {}
    return float(s.get("stop_within_m", 5.0)) if inflight_mode(cfg) else None


def fence_stop_out_m(cfg):
    """T9-97: in in-flight mode a geofence exit stops a run only beyond this many metres outside
    (safety.geofence_stop_out_m; None = at once). Other modes: None (the old rule)."""
    s = cfg.get("safety") or {}
    v = s.get("geofence_stop_out_m")
    return (None if v is None else float(v)) if inflight_mode(cfg) else None


def runtime_params(params, cfg):
    """D57 b: the parameters the AGENTS fly by. Every run-time separation rule (holds, yields,
    landing and take-off checks, the beside spare's steering) uses R_SAFE + safety.runtime_buffer_m
    where it used R_SAFE (in-flight mode; other modes buffer 0). The planner, the harness's safety monitor and the pass checks keep the
    real R_SAFE from test/params.yaml (pass it the plain `params`). The real value stays in
    R_SAFE_PASS for logging."""
    buf = float((cfg.get("safety") or {}).get("runtime_buffer_m", 0.0)) if inflight_mode(cfg) else 0.0
    return dict(params, R_SAFE=params["R_SAFE"] + buf, R_SAFE_PASS=params["R_SAFE"], RUNTIME_BUFFER_M=buf)

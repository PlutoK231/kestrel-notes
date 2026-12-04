"""
messages.py - the T10 TRACK message (design T10_CONDUCTOR.md section 5; task T10 part B item 1).

The conductor at the GCS sends every airborne or preparing drone, once per sim second, the next
6 s of that drone's committed track: 13 points 0.5 s apart. On the radio it is a unicast with
per-hop ACK (radio.py's POI_REPORT path). This file turns the conductor's TRACK (a dict, see
mission/agents/swap_gcs.py: seq, t_start, dt, points, arm, land_k) into the bytes that go on the
air and back, so the radio model charges the real size and the follower receives exactly what
the bytes can carry (positions rounded to 0.1 m).

Layout (little endian, 94 bytes):
    0   u8      message type (TRACK_TYPE)
    1   u8      drone id (its index in the manifest)
    2   u32     sequence number (the conductor's tick count)
    6   u16     spare (0)
    8   f32     t_start: sim time (s) of point 0
    12  u8      dt in tenths of a second (5 = 0.5 s)
    13  u8      number of points (13)
    14  13 x 3 x i16   x, y, z of each point in decimetres, relative to the GCS
    92  u16     flags: bits 0-3 = LAND at point k (k + 1; 0 = no LAND), bit 4 ARM, bit 5 DISARM

Positions are relative to the GCS so int16 decimetres (+-3,276 m) cover the whole field.
"""
import struct

import numpy as np

TRACK_TYPE = 0x54          # "T"
N_POINTS = 13
MAX_POINTS = 25            # T12-57: a TRACK may also carry the plan AFTER its 6 committed seconds (conductor.track_ahead_s)
_HEAD = struct.Struct("<BBIHfBB")          # 14 bytes
_FLAGS = struct.Struct("<H")
TRACK_BYTES = _HEAD.size + N_POINTS * 3 * 2 + _FLAGS.size     # 94

ARM_BIT = 1 << 4
DISARM_BIT = 1 << 5
WORK_BIT = 1 << 6            # T12-10: this drone is WORKING on a place (a surveyor or a relay): it never holds


def encode_track(msg, drone_id, gcs_xyz):
    """The conductor's TRACK dict -> 94 bytes. Raises ValueError if it does not fit."""
    pts = np.asarray(msg["points"], float).reshape(-1, 3)
    if not N_POINTS <= len(pts) <= MAX_POINTS:
        raise ValueError(f"TRACK needs {N_POINTS} to {MAX_POINTS} points, got {len(pts)}")
    rel = np.rint((pts - np.asarray(gcs_xyz, float)[None, :]) * 10.0)
    if np.abs(rel).max() > 32767:
        raise ValueError("TRACK point too far from the GCS for int16 decimetres")
    dt10 = int(round(float(msg["dt"]) * 10.0))
    if not 1 <= dt10 <= 255:
        raise ValueError(f"TRACK dt {msg['dt']} out of range")
    flags = 0
    k = msg.get("land_k")
    if k is not None:
        if not 0 <= int(k) < min(len(pts), 15):
            raise ValueError(f"land_k {k} out of range")
        flags |= int(k) + 1
    if msg.get("arm"):
        flags |= ARM_BIT
    if msg.get("disarm"):
        flags |= DISARM_BIT
    if msg.get("work"):
        flags |= WORK_BIT
    head = _HEAD.pack(TRACK_TYPE, int(drone_id), int(msg["seq"]) & 0xFFFFFFFF, 0, float(msg["t_start"]),
                      dt10, len(pts))
    body = rel.astype("<i2").tobytes()
    return head + body + _FLAGS.pack(flags)


def decode_track(data, gcs_xyz):
    """94 bytes -> the TRACK dict the follower uses (points as a (13, 3) array in metres, world
    frame), plus "drone_id"."""
    if len(data) < TRACK_BYTES:
        raise ValueError(f"TRACK is at least {TRACK_BYTES} bytes, got {len(data)}")
    typ, drone_id, seq, _spare, t_start, dt10, n = _HEAD.unpack_from(data, 0)
    if typ != TRACK_TYPE or not N_POINTS <= n <= MAX_POINTS or len(data) != _HEAD.size + n * 6 + _FLAGS.size:
        raise ValueError("not a TRACK")
    rel = np.frombuffer(data, dtype="<i2", count=n * 3, offset=_HEAD.size).reshape(n, 3)
    pts = rel.astype(float) / 10.0 + np.asarray(gcs_xyz, float)[None, :]
    (flags,) = _FLAGS.unpack_from(data, _HEAD.size + n * 6)
    k = flags & 0xF
    return {"seq": seq, "drone_id": drone_id, "t_start": float(t_start), "dt": dt10 / 10.0, "points": pts,
            "land_k": (k - 1) if k else None, "arm": bool(flags & ARM_BIT), "disarm": bool(flags & DISARM_BIT),
            "work": bool(flags & WORK_BIT)}


def heartbeat_extra(track_seq, track_err_m):
    """The two heartbeat fields T10 adds (design section 5): the last TRACK sequence the drone
    holds and its tracking error (m, rounded to 0.1 m). They go into the heartbeat's `extra`."""
    return {"track_seq": int(track_seq), "track_err_m": round(float(track_err_m), 1)}


# ---------------------------------------------------------------------------------------------
# T10 Review 2 item 1b: every HEARTBEAT also carries the drone's own next 3 s of its TRACK
# (points at +1, +2, +3 s after the heartbeat's time), so a neighbour's CPA brake can predict it
# along its plan instead of a straight line. 3 points x 3 int16 decimetres relative to the GCS
# = 18 bytes (radio.size_bytes.HEARTBEAT_T10_EXTRA counts it with track_seq / track_err_m).
PATH_POINTS = 3
PATH_BYTES = PATH_POINTS * 3 * 2          # 18


def encode_path(points, gcs_xyz):
    """[(x, y, z)] x 3 -> 18 bytes."""
    P = np.asarray(points, float).reshape(-1, 3)
    if len(P) != PATH_POINTS:
        raise ValueError(f"a heartbeat path has {PATH_POINTS} points, got {len(P)}")
    rel = np.rint((P - np.asarray(gcs_xyz, float)[None, :]) * 10.0)
    if np.abs(rel).max() > 32767:
        raise ValueError("path point too far from the GCS for int16 decimetres")
    return rel.astype("<i2").tobytes()


def decode_path(data, gcs_xyz):
    """18 bytes -> [[x, y, z]] x 3 (metres, world frame)."""
    if len(data) != PATH_BYTES:
        raise ValueError(f"a heartbeat path is {PATH_BYTES} bytes, got {len(data)}")
    rel = np.frombuffer(data, dtype="<i2", count=PATH_POINTS * 3).reshape(PATH_POINTS, 3)
    return (rel.astype(float) / 10.0 + np.asarray(gcs_xyz, float)[None, :]).tolist()


def as_sent(points, gcs_xyz):
    """The path exactly as a neighbour receives it (rounded to the 0.1 m the 18 bytes carry)."""
    return decode_path(encode_path(points, gcs_xyz), gcs_xyz)

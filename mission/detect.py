"""
detect.py - find ArUco markers in a drone's OWN camera images and work out
where they are on the ground (SPEC section 7).

Pieces, from simple to complex:
  * pixel_to_ground()  pinhole model: a pixel + the drone's position and heading
                       -> a point on flat ground (z = 0)
  * Confirmer          the confirmation rule: an id counts as detected once it is
                       seen in >= 3 frames within 1 s of sim time. It also groups
                       frames into "sightings" (one sighting per fly-over).
  * find_markers()     OpenCV ArUco DICT_4X4_50, parameters for small markers
  * make_report_images()  128x128 crop around the marker + whole frame at 320x240
  * CameraDetector     subscribes to the drone's camera topic (from the manifest),
                       runs the above on every frame and calls back on each
                       confirmed sighting.

Image orientation (camera straight down, measured in T3/T4): the top of the
image points the way the drone faces, the right of the image is to its right.

Fair play: only the drone's own camera topic and its own telemetry are used.
"""

import math
import os
import statistics
import threading
import time
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np


# ---------------------------------------------------------------------------
# Pinhole model
# ---------------------------------------------------------------------------
def pixel_to_ground(u, v, image_w, image_h, fx, x, y, height, heading_deg):
    """Ground point (ENU x, y) seen at pixel (u, v) by a camera pointing straight down.

    (x, y, height): the camera's position (height above flat ground).
    heading_deg: which way the top of the image points (0 = north, 90 = east).
    Ground offset = pixel offset from the image centre * height / fx (SPEC 7),
    rotated by the heading.
    """
    right = (u - image_w / 2.0) * height / fx          # metres to the drone's right
    forward = -(v - image_h / 2.0) * height / fx       # metres ahead (image rows grow downwards)
    h = math.radians(heading_deg)
    # Facing heading h: "ahead" = (sin h, cos h), "right" = (cos h, -sin h) in ENU.
    return (x + forward * math.sin(h) + right * math.cos(h),
            y + forward * math.cos(h) - right * math.sin(h))


# ---------------------------------------------------------------------------
# Confirmation rule and sightings
# ---------------------------------------------------------------------------
@dataclass
class Sighting:
    """All frames of one marker id during one fly-over."""
    marker_id: int
    frames: list = field(default_factory=list)   # (t, est_x, est_y, extra) per frame
    confirmed_at: int = None                     # index of the frame that confirmed it

    @property
    def last_t(self):
        return self.frames[-1][0]


class Confirmer:
    """Groups frames into sightings and applies the confirmation rule.

    add() returns the Sighting when THIS frame confirms it (once per sighting),
    else None. A sighting ends when its id has not been seen for gap_s sim seconds;
    closed sightings are collected by pop_closed()."""

    def __init__(self, min_frames, window_s, gap_s):
        self.min_frames, self.window_s, self.gap_s = min_frames, window_s, gap_s
        self.open = {}          # marker id -> Sighting
        self.closed = []

    def add(self, marker_id, t, est_x, est_y, extra=None):
        s = self.open.get(marker_id)
        if s is not None and t - s.last_t > self.gap_s:
            self.closed.append(self.open.pop(marker_id))
            s = None
        if s is None:
            s = self.open[marker_id] = Sighting(marker_id)
        s.frames.append((t, est_x, est_y, extra))
        if s.confirmed_at is None:
            recent = [f for f in s.frames if t - f[0] <= self.window_s]
            if len(recent) >= self.min_frames:
                s.confirmed_at = len(s.frames) - 1
                return s
        return None

    def confirming_frames(self, s):
        """The frames that confirmed s: those within window_s before the confirming frame."""
        t = s.frames[s.confirmed_at][0]
        return [f for f in s.frames[:s.confirmed_at + 1] if t - f[0] <= self.window_s]

    def tick(self, t):
        """Close sightings not seen for gap_s (call with the current frame time)."""
        for mid in [m for m, s in self.open.items() if t - s.last_t > self.gap_s]:
            self.closed.append(self.open.pop(mid))

    def pop_closed(self, close_all=False):
        if close_all:
            self.closed.extend(self.open.values())
            self.open.clear()
        out, self.closed = self.closed, []
        return out


# ---------------------------------------------------------------------------
# ArUco
# ---------------------------------------------------------------------------
def threshold_windows(cfg, width_px=None):
    """(min, max, step) of the adaptive threshold windows for an image this wide. The configured sizes
    are pixels of an image thresh_ref_width_px wide (640, the shipped camera); on a 4K image the same
    plate is six times larger, so they scale with the width (Dev 1's T11-A1, which the 4K flights of
    T11 used: 19 / 139 / 60). At the reference width, or with no width given, nothing changes."""
    lo, hi, step = (int(cfg[k]) for k in ("thresh_win_min", "thresh_win_max", "thresh_win_step"))
    k = (float(width_px) / float(cfg.get("thresh_ref_width_px", 640))) if width_px else 1.0
    if k == 1.0:
        return lo, hi, step
    return int(round(lo * k)) | 1, int(round(hi * k)) | 1, int(round(step * k))     # (windows must be odd)


def make_aruco_detector(cfg, width_px=None):
    """OpenCV ArUco detector for the dictionary in the manifest, tuned for small
    markers (about 31 px across at 20 m). Settings in mission.yaml 'detect'; width_px: the images'
    real width (threshold_windows above)."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg["aruco_dictionary"]))
    p = cv2.aruco.DetectorParameters()
    p.minMarkerPerimeterRate = cfg["min_perimeter_rate"]
    p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = threshold_windows(cfg, width_px)
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary, p)


def find_markers(detector, image_bgr):
    """[(marker id, centre u, centre v)] for every marker in the image."""
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return []
    out = []
    for c, i in zip(corners, ids.flatten()):
        u, v = c.reshape(4, 2).mean(axis=0)
        out.append((int(i), float(u), float(v)))
    return out


def make_report_images(image_bgr, u, v, crop_px, frame_size, quality):
    """JPEG bytes of (crop around the marker, whole frame downscaled), SPEC 7."""
    h, w = image_bgr.shape[:2]
    half = crop_px // 2
    left = int(min(max(round(u) - half, 0), w - crop_px))   # keep the crop inside the image
    top = int(min(max(round(v) - half, 0), h - crop_px))
    crop = image_bgr[top:top + crop_px, left:left + crop_px]
    small = cv2.resize(image_bgr, tuple(frame_size), interpolation=cv2.INTER_AREA)
    params = [cv2.IMWRITE_JPEG_QUALITY, quality]
    return cv2.imencode(".jpg", crop, params)[1].tobytes(), cv2.imencode(".jpg", small, params)[1].tobytes()


def image_from_msg(msg):
    """sensor_msgs/Image (rgb8 or bgr8) -> OpenCV BGR array, without cv_bridge
    (cv_bridge in the image fails with NumPy 2; see the T3 report)."""
    img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    if msg.encoding == "rgb8":
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img


# ---------------------------------------------------------------------------
# Camera subscriber
# ---------------------------------------------------------------------------
def camera_clock_offset(samples, max_s=None):
    """The camera-vs-autopilot clock offset used to look up the drone's pose at a frame's time:
    the median of (frame time - autopilot time when the frame ARRIVED), clamped to +-max_s.
    T13-2 (camera run B, 8d011810): with 11 4K cameras the frames arrived about 2.5 sim s late,
    and the median took that delivery lag as the clock offset; positions were read at arrival,
    not at capture, 24-25 m ahead in a 9.5 m/s sweep. The two clocks share the simulator's time
    base (T4 measured +0.06 s), so a larger offset can only be delivery lag. None: no clamp."""
    if not samples:
        return 0.0
    m = statistics.median(samples)
    if max_s is None:
        return m
    return max(-float(max_s), min(float(max_s), m))


class CameraDetector:
    """Runs the detector on every frame of ONE drone's own camera.

    drone: the fleet.Drone handle (own telemetry, for pose_at).
    on_confirmed(sighting, frame_bgr, u, v): called when a sighting is confirmed;
        each frame's 'extra' holds (u, v, gap_s, height).
    on_closed(sighting): called when a sighting ends.
    frames_dir: if set, every frame is saved there as JPEG (for checking misses
        after the run; never committed).
    """

    def __init__(self, node, drone, dcfg, hfov_rad, valid_ids, on_confirmed, on_closed, frames_dir=None,
                 callback_group=None):
        """Frame times (sighting frames, confirmation) stay on the camera clock; only the
        position lookup is shifted by clock_offset (logged per detection).
        callback_group (T6b): lets several cameras be processed in parallel threads."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        self.drone, self.cfg, self.hfov = drone, dcfg, hfov_rad
        self.valid_ids = set(valid_ids)
        self.on_confirmed, self.on_closed = on_confirmed, on_closed
        self.frames_dir = frames_dir
        self.aruco = make_aruco_detector(dcfg)
        self.aruco_width = None        # the image width self.aruco was made for (set at the first image)
        self.confirmer = Confirmer(dcfg["confirm_frames"], dcfg["confirm_window_s"], dcfg["sighting_gap_s"])
        self.lock = threading.Lock()
        # Camera clock vs autopilot clock. Image timestamps are Gazebo sim time; the
        # autopilot's boot clock runs at the same rate but a little behind (about
        # 0.06 s, T4). Each frame we note (image time - autopilot time on arrival) and
        # use the running median to look up the drone's position at the image time.
        # Without this, every estimate was ~0.65 m ahead in the direction of flight (T4 run A).
        self.offset_samples = deque(maxlen=dcfg["clock_offset_samples"])
        self.clock_offset = 0.0
        self.active = False            # set True once the drone is surveying
        self.stats = {"frames": 0, "no_pose": 0, "markers_seen": 0, "invalid_ids": 0, "proc_wall_s": 0.0}
        node.create_subscription(Image, drone.info.camera_topic, self._on_image, qos_profile_sensor_data,
                                 callback_group=callback_group)

    def _on_image(self, msg):
        if not self.active:
            return
        w0 = time.time()
        # The image's timestamp is Gazebo sim time; in this lock-step simulator the
        # autopilot boot clock runs on the same time base (measured in T4, see report).
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.drone.sim_time()
        img = image_from_msg(msg)
        with self.lock:
            if img.shape[1] != self.aruco_width:       # T12 Review 5: the windows fit the real image
                self.aruco, self.aruco_width = make_aruco_detector(self.cfg, img.shape[1]), img.shape[1]
            if self.cfg["clock_offset_correction"] and now is not None:
                self.offset_samples.append(t - now)
                self.clock_offset = camera_clock_offset(self.offset_samples, self.cfg.get("clock_offset_max_s"))
            self.stats["frames"] += 1
            if self.frames_dir:
                cv2.imwrite(os.path.join(self.frames_dir, f"{t:010.3f}.jpg"), img,
                            [cv2.IMWRITE_JPEG_QUALITY, self.cfg["frame_save_quality"]])
            self.confirmer.tick(t)
            for s in self.confirmer.pop_closed():
                self.on_closed(s)
            markers = find_markers(self.aruco, img)
            if markers:
                pose = self.drone.pose_at(t - self.clock_offset)
                if pose is None:
                    self.stats["no_pose"] += 1
                    markers = []
            fx = (img.shape[1] / 2.0) / math.tan(self.hfov / 2.0)
            for mid, u, v in markers:
                self.stats["markers_seen"] += 1
                if mid not in self.valid_ids:          # not one of the manifest's ids
                    self.stats["invalid_ids"] += 1
                    continue
                x, y, z, heading, gap = pose
                height = z - self.cfg["ground_z_m"]
                ex, ey = pixel_to_ground(u, v, img.shape[1], img.shape[0], fx, x, y, height, heading)
                s = self.confirmer.add(mid, t, ex, ey, (u, v, gap, height))
                if s is not None:
                    self.on_confirmed(s, img, u, v)
            self.stats["proc_wall_s"] += time.time() - w0

    def finish(self):
        """Close every open sighting (call at the end of the survey)."""
        with self.lock:
            self.active = False
            for s in self.confirmer.pop_closed(close_all=True):
                self.on_closed(s)

#!/usr/bin/env python3
"""
t8_make_video.py - assemble the demo video (T8 item 5.3) from a storyboard. MP4, 1920 x 1080, 25 fps.

    python3 -m analysis.t8_make_video docs/video/storyboard.yaml --out demo.mp4

The storyboard (YAML) is a list of segments, played in order:

  - card: "UAV-X Stage 2 - team mpstme_skyquest\\nOne line about the problem"   # a title card
    seconds: 6
  - topdown: runs/<run folder>          # a top-down animation from our logs (analysis/t8_topdown.py)
    t0: 100                             # sim seconds
    t1: 520
    speed: 20                           # sim seconds per video second
    zoom: whole                         # whole | apron | line
    caption: "Launch: relays first, then the line"
  - images: [a.jpg, b.jpg]              # a still grid of pictures; labels: [..], cols: 4, title: ".."
    seconds: 8
  - clip: runs/demo_rec/panel.mp4       # a recording (panel or Gazebo, mission/tools/t8_record.py)
    start: 120                          # seconds into the recording
    seconds: 20
    caption: "A relay killed from the panel; the chain heals"
    speed: 4                            # optional: play 4x faster (part lasts seconds / speed)

Every segment gets its caption as a band along the bottom (drawn with matplotlib, laid over
with ffmpeg, so no special ffmpeg build is needed). The parts are made in a temporary folder
next to the output and joined at the end. Keep the MP4 out of git (CLAUDE.md rule 9).
"""

import argparse
import os
import shutil
import subprocess
import sys

import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt          # noqa: E402

W, H, FPS = 1920, 1080, 25


def ffmpeg():
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return "ffmpeg"


def run(cmd):
    subprocess.run(cmd, check=True)


def png_card(path, text, size=44):
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    fig.patch.set_facecolor("#12151b")
    fig.text(0.5, 0.5, text, ha="center", va="center", color="white", fontsize=size, wrap=True,
             linespacing=1.5)
    fig.savefig(path, dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)


def png_caption(path, text):
    """A transparent 1920 x 1080 image with a dark band and the caption at the bottom."""
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    fig.patch.set_alpha(0.0)
    ax = fig.add_axes([0, 0, 1, 0.11])
    ax.axis("off")
    ax.add_patch(plt.Rectangle((0, 0), 1, 1, transform=ax.transAxes, color="black", alpha=0.72))
    import textwrap                          # a long caption wraps onto two lines, a little smaller
    lines = textwrap.wrap(text, 95) if len(text) > 95 else [text]
    ax.text(0.5, 0.5, "\n".join(lines), ha="center", va="center", color="white",
            fontsize=30 if len(lines) == 1 else 25, linespacing=1.3, transform=ax.transAxes)
    fig.savefig(path, dpi=100, transparent=True)
    plt.close(fig)


def png_grid(path, images, labels, cols, title):
    """1920 x 1080 dark image: the pictures in a grid (cols wide), a label under each."""
    import matplotlib.image as mpimg
    n = len(images)
    rows = max(1, -(-n // cols))
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    fig.patch.set_facecolor("#12151b")
    top = 0.90 if title else 0.97
    if title:
        fig.text(0.5, 0.95, title, ha="center", va="center", color="white", fontsize=30)
    cell_h = (top - 0.13) / rows                      # leave the bottom band for the caption
    for k, f in enumerate(images):
        r, c = divmod(k, cols)
        ax = fig.add_axes([0.02 + c * 0.96 / cols, top - (r + 1) * cell_h + 0.03, 0.96 / cols - 0.01, cell_h - 0.04])
        ax.imshow(mpimg.imread(f))
        ax.axis("off")
        if k < len(labels):
            ax.set_title(labels[k], color="white", fontsize=16, pad=4)
    fig.savefig(path, dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)


def scale_pad():
    return f"scale={W}:{H}:force_original_aspect_ratio=decrease,pad={W}:{H}:(ow-iw)/2:(oh-ih)/2:color=black,fps={FPS}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("storyboard")
    ap.add_argument("--out", required=True)
    ap.add_argument("--var", action="append", default=[],
                    help="NAME=VALUE: replace NAME in the storyboard's paths and captions "
                         "(e.g. CAM=runs/<camera run folder>, REC=runs/<recordings>)")
    a = ap.parse_args()
    story = yaml.safe_load(open(a.storyboard))
    subs = dict(v.split("=", 1) for v in a.var)

    def fill(x):
        if isinstance(x, list):                               # (T12: image lists too, e.g. RUN/images/...)
            return [fill(v) for v in x]
        if isinstance(x, str):
            for k in sorted(subs, key=len, reverse=True):     # REC_KILL before REC
                x = x.replace(k, subs[k])
        return x
    story = [{k: fill(v) for k, v in seg.items()} for seg in story]
    for seg in story:                                         # a recording that was never made: drop it
        if "clip" in seg and not os.path.exists(seg["clip"]):
            print(f"note: {seg['clip']} not found; segment left out")
    story = [seg for seg in story if "clip" not in seg or os.path.exists(seg["clip"])]
    for seg in story:                                         # 'END' = the run's last sim second
        if seg.get("t1") == "END":
            del seg["t1"]
    work = os.path.splitext(a.out)[0] + "_parts"
    os.makedirs(work, exist_ok=True)
    ff = ffmpeg()
    parts = []
    for i, seg in enumerate(story):
        part = os.path.join(work, f"part_{i:02d}.mp4")
        src = os.path.join(work, f"src_{i:02d}.mp4")
        if "card" in seg:
            img = os.path.join(work, f"card_{i:02d}.png")
            png_card(img, seg["card"], seg.get("size", 44))
            run([ff, "-y", "-loglevel", "error", "-loop", "1", "-i", img, "-t", str(seg.get("seconds", 5)),
                 "-vf", scale_pad(), "-c:v", "libx264", "-pix_fmt", "yuv420p", part])
            parts.append(part)
            print(f"[{i}] card {seg.get('seconds', 5)} s")
            continue
        if "images" in seg:
            # T8: a still grid of pictures (e.g. the report images of an earlier camera mission),
            # each with its own small label, then the caption band like every other segment
            img = os.path.join(work, f"grid_{i:02d}.png")
            png_grid(img, seg["images"], seg.get("labels") or [], seg.get("cols", 4), seg.get("title", ""))
            run([ff, "-y", "-loglevel", "error", "-loop", "1", "-i", img, "-t", str(seg.get("seconds", 8)),
                 "-vf", scale_pad(), "-c:v", "libx264", "-pix_fmt", "yuv420p", src])
        elif "topdown" in seg:
            cmd = [sys.executable, "-m", "analysis.t8_topdown", seg["topdown"], "--out", src,
                   "--speed", str(seg.get("speed", 20)), "--fps", str(FPS), "--zoom", seg.get("zoom", "whole"),
                   "--title", seg.get("title", "")]
            for k in ("t0", "t1"):
                if k in seg:
                    cmd += [f"--{k}", str(seg[k])]
            run(cmd)
        elif "clip" in seg:
            # speed: play the clip faster (a panel recorded at real-time factor 0.17 looks frozen);
            # start / seconds are in the recording's own time, the part lasts seconds / speed.
            sp = float(seg.get("speed", 1))
            vf = (f"setpts=PTS/{sp}," if sp != 1 else "") + scale_pad()
            run([ff, "-y", "-loglevel", "error", "-ss", str(seg.get("start", 0)), "-t", str(seg.get("seconds", 10)),
                 "-i", seg["clip"], "-vf", vf, "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", src])
        else:
            raise SystemExit(f"segment {i}: needs card, images, topdown or clip")
        cap = os.path.join(work, f"cap_{i:02d}.png")
        png_caption(cap, seg.get("caption", ""))
        run([ff, "-y", "-loglevel", "error", "-i", src, "-i", cap, "-filter_complex",
             f"[0:v]{scale_pad()}[v];[v][1:v]overlay=0:0", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-r", str(FPS),
             part])
        parts.append(part)
        print(f"[{i}] {next(k for k in ('images', 'topdown', 'clip') if k in seg)}: {seg.get('caption', '')}")
    lst = os.path.join(work, "list.txt")
    with open(lst, "w") as f:
        f.writelines(f"file '{os.path.abspath(p)}'\n" for p in parts)
    run([ff, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst, "-c:v", "libx264",
         "-pix_fmt", "yuv420p", "-r", str(FPS), "-movflags", "+faststart", a.out])
    probe = subprocess.run([ff, "-i", a.out], capture_output=True, text=True).stderr
    dur = next((l.strip() for l in probe.splitlines() if "Duration" in l), "")
    print(f"{a.out}: {dur}")
    if not story or os.environ.get("KEEP_PARTS") != "1":
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()

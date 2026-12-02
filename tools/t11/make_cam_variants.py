#!/usr/bin/env python3
"""
make_cam_variants.py - T11 part A item 1: camera variants of the shipped drone, through the kit's
own custom-drone registry (uavsim/docs/CUSTOM_DRONES.md, level 2: "a variant of the shipped drone").

    python3 tools/t11/make_cam_variants.py            (from the repo; safe to run again)

For each variant below it writes three small files, every one DERIVED from the shipped file so
that a kit update is picked up by running this again:

    uavsim/models/gimbal_small_3d_<tag>/model.sdf, model.config
        the shipped gimbal (models/gimbal_small_3d) with ONLY the camera's <width> / <height>
        changed (same 2.0 rad horizontal field of view, same 10 Hz, same links, masses, joints);
        its meshes are the shipped model's (model://gimbal_small_3d/meshes/...).
    uavsim/registry/payloads/gimbal_camera_3axis_<tag>/
        the shipped camera payload pointing at that model.
    uavsim/registry/vehicles/iris_gimbal_<tag>.yaml
        the shipped Iris (airframe, parameters) carrying that payload.

Nothing of the kit is changed; the shipped ardupilot_iris_gimbal stays as it is.
"""
import os
import re
import shutil

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
U = os.path.join(REPO, "uavsim")
VARIANTS = {"4k": (3840, 2160), "1440p": (2560, 1440), "1080p": (1920, 1080)}


def main():
    sdf = open(os.path.join(U, "models/gimbal_small_3d/model.sdf")).read()
    cfg = open(os.path.join(U, "models/gimbal_small_3d/model.config")).read()
    pdir = os.path.join(U, "registry/payloads/gimbal_camera_3axis")
    for tag, (w, h) in VARIANTS.items():
        model = f"gimbal_small_3d_{tag}"
        mdir = os.path.join(U, "models", model)
        os.makedirs(mdir, exist_ok=True)
        s = sdf.replace('<model name="gimbal_small_3d">', f'<model name="{model}">', 1)
        s, n1 = re.subn(r"<width>\d+</width>", f"<width>{w}</width>", s)
        s, n2 = re.subn(r"<height>\d+</height>", f"<height>{h}</height>", s)
        assert n1 == 1 and n2 == 1, "the shipped gimbal's camera block changed: look at it"
        # meshes stay the shipped model's
        s = s.replace("model://gimbal_small_3d_" + tag + "/meshes", "model://gimbal_small_3d/meshes")
        open(os.path.join(mdir, "model.sdf"), "w").write(s)
        open(os.path.join(mdir, "model.config"), "w").write(
            re.sub(r"<name>.*?</name>", f"<name>Gimbal Small 3D ({w}x{h} camera, team variant T11)</name>", cfg, count=1))
        payload = f"gimbal_camera_3axis_{tag}"
        qdir = os.path.join(U, "registry/payloads", payload)
        if os.path.isdir(qdir):
            shutil.rmtree(qdir)
        shutil.copytree(pdir, qdir)
        y = open(os.path.join(qdir, "payload.yaml")).read()
        y = y.replace("id: gimbal_camera_3axis", f"id: {payload}", 1)
        y = y.replace("3-axis gimbal (models/gimbal_small_3d) carrying a forward camera.",
                      f"TEAM VARIANT (T11): the shipped 3-axis gimbal with a {w}x{h} camera (models/{model}).")
        open(os.path.join(qdir, "payload.yaml"), "w").write(y)
        f = open(os.path.join(qdir, "fragment.sdf.j2")).read()
        assert "model://gimbal_small_3d</uri>" in f
        open(os.path.join(qdir, "fragment.sdf.j2"), "w").write(f.replace("model://gimbal_small_3d</uri>", f"model://{model}</uri>"))
        v = open(os.path.join(U, "registry/vehicles/ardupilot_iris_gimbal.yaml")).read()
        v = re.sub(r"^id: .*$", f"id: iris_gimbal_{tag}", v, count=1, flags=re.M)
        assert "type: gimbal_camera_3axis" in v
        v = v.replace("type: gimbal_camera_3axis", f"type: {payload}")
        v = f"# TEAM VARIANT (T11, tools/t11/make_cam_variants.py): the shipped ardupilot_iris_gimbal with a {w}x{h} camera.\n" + v
        open(os.path.join(U, "registry/vehicles", f"iris_gimbal_{tag}.yaml"), "w").write(v)
        print(f"iris_gimbal_{tag}: {w}x{h}")


if __name__ == "__main__":
    main()

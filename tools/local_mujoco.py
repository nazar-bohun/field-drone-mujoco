"""Run the submission's shared mission against real, local MuJoCo camera frames.

This native harness consumes the Viam JSON geometry and lights directly. It
exercises the installed physics engine and the shared mission without starting
a Viam machine or contacting the registry. Poses use the configured world frame.
"""

import argparse
import asyncio
import hashlib
import json
import platform
import sys
import time
from io import BytesIO
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.mission import CASES, HOME, SITE, reset_scene, run_mission

HIDDEN_POSITION = (3.0, 1.8, .07)


def numbers(values):
    return " ".join(str(float(value)) for value in values)


def scene_xml(config, remove_post=False):
    resources = {entry["name"]: entry for entry in config["components"]}
    world = resources["sim-world"]["attributes"]
    camera = resources["scene-cam"]
    view = camera["attributes"]
    light = world["lighting"]
    xml = ET.Element("mujoco", model="field drone observation")
    ET.SubElement(xml, "option", timestep="0.002", integrator="implicitfast")
    visual = ET.SubElement(xml, "visual")
    ET.SubElement(visual, "global", offwidth=str(view["width"]), offheight=str(view["height"]))
    ET.SubElement(visual, "quality", shadowsize=str(light["shadow_size"]), offsamples="4")
    ET.SubElement(visual, "headlight", active="0", ambient="0 0 0", diffuse="0 0 0", specular="0 0 0")
    worldbody = ET.SubElement(xml, "worldbody")
    ET.SubElement(worldbody, "geom", name="floor", type="plane", size="0 0 .05", rgba=".3 .35 .4 1")
    for lamp in light["lights"]:
        if lamp["type"] != "directional":
            raise ValueError("The native mirror currently supports directional lights")
        ET.SubElement(worldbody, "light", directional="true", pos=numbers(lamp["position"]),
                      dir=numbers(lamp["direction"]), diffuse=numbers(lamp["color"]),
                      castshadow=str(lamp["shadows"]).lower())
    for prop in world["props"]:
        name = prop["name"]
        if remove_post and name == "shade-post":
            continue
        if prop["type"] != "cube":
            raise ValueError(f"Unexpected prop type for {name}")
        body = ET.SubElement(worldbody, "body", name=name, pos=numbers(prop["position"]))
        dynamic = not prop["fixed"]
        if dynamic:
            ET.SubElement(body, "freejoint", name=name)
        half_size = [prop["size"] * scale / 2 for scale in prop["scale"]]
        ET.SubElement(body, "geom", name=name, type="box", size=numbers(half_size),
                      rgba=numbers(prop["color"] + [1]), mass=str(prop.get("mass", .05)),
                      priority="1", solref=".004 1", contype="3" if dynamic else "1")
    translation = camera["frame"]["translation"]
    eye = np.array([translation[axis] / 1000 for axis in "xyz"])
    look = np.array(view["target"]) - eye
    right = np.cross(look, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, look)
    up /= np.linalg.norm(up)
    ET.SubElement(worldbody, "camera", name="scene-cam", pos=numbers(eye),
                  xyaxes=numbers([*right, *up]), fovy=str(view["fov_deg"]))
    return ET.tostring(xml, encoding="unicode")


class LocalScene:
    def __init__(self, config, remove_post=False):
        self.model = mujoco.MjModel.from_xml_string(scene_xml(config, remove_post))
        self.data = mujoco.MjData(self.model)
        settings = next(c for c in config["components"] if c["name"] == "scene-cam")["attributes"]
        self.renderer = mujoco.Renderer(self.model, height=settings["height"], width=settings["width"])
        mujoco.mj_forward(self.model, self.data)

    def close(self):
        self.renderer.close()

    def _place(self, name, position):
        joint = self.model.joint(name)
        q = int(joint.qposadr[0])
        v = int(joint.dofadr[0])
        self.data.qpos[q:q+7] = [*position, 1., 0., 0., 0.]
        self.data.qvel[v:v+6] = 0.
        mujoco.mj_forward(self.model, self.data)

    def _settle(self):
        # Advance contact dynamics for a quarter simulated second, then use
        # the body's measured world pose after contact with the pad.
        mujoco.mj_step(self.model, self.data, nstep=125)
        mujoco.mj_forward(self.model, self.data)

    async def reset(self, hidden=False):
        mujoco.mj_resetData(self.model, self.data)
        if hidden:
            self._place("marker", HIDDEN_POSITION)
        self._settle()

    async def move(self, position):
        self._place("drone", position)
        self._settle()

    async def pose(self):
        return tuple(self.data.body("drone").xpos.tolist())

    async def capture(self):
        self.renderer.update_scene(self.data, camera="scene-cam")
        self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
        self.renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        rgb = self.renderer.render()
        buffer = BytesIO()
        Image.fromarray(rgb).save(buffer, format="JPEG", quality=90)
        return buffer.getvalue()


def pixels(data):
    return np.array(Image.open(BytesIO(data)).convert("RGB"), dtype=float)


async def run_all(out, repetitions):
    out.mkdir(exist_ok=True, parents=True)
    records, illumination = [], {}
    for variant in ("default", "shadow"):
        suffix = "-shadow" if variant == "shadow" else ""
        config_file = ROOT / "machine-configs" / ("mujoco" + suffix + ".json")
        config = json.loads(config_file.read_text())
        scene = LocalScene(config)
        try:
            for repeat in range(1, repetitions + 1):
                for case in CASES:
                    timing = time.perf_counter()
                    baseline = await reset_scene(scene, case)
                    def save_frame(phase, data):
                        # Store content once per distinct frame. A trial records
                        # the SHA, so identical repeated images share a file.
                        digest = hashlib.sha256(data).hexdigest()
                        destination = out / (digest + ".jpg")
                        if not destination.exists():
                            destination.write_bytes(data)
                        if repeat == 1 and (case == "go" or (case == "hidden" and phase == "site")):
                            (out / f"{variant}-{case}-{phase}.jpg").write_bytes(data)
                    result = await run_mission(scene, case, on_frame=save_frame)
                    records.append(dict(lighting=variant, repetition=repeat, case=case,
                                        config_sha256=hashlib.sha256(config_file.read_bytes()).hexdigest(),
                                        reset=baseline, result=result,
                                        reset_and_run_s=time.perf_counter() - timing))
            # Compare two renders of the exact same landed state and light.
            # Removing the post for the control isolates its shadow on the
            # target from the brightness change caused by lowering the light.
            await scene.reset()
            await scene.move(SITE)
            with_post = pixels(await scene.capture())
        finally:
            scene.close()
        control = LocalScene(config, remove_post=True)
        try:
            await control.reset()
            await control.move(SITE)
            unobstructed = await control.capture()
            if variant == "shadow":
                (out / "shadow-go-site-without-post.jpg").write_bytes(unobstructed)
            without_post = pixels(unobstructed)
        finally:
            control.close()
        red, green, blue = without_post.transpose(2, 0, 1)
        # Interior magenta pixels in the unobstructed frame identify the
        # target at the same pixel coordinates in both captures.
        mask = (np.minimum(red, blue) > 1.6 * green + 22) & (np.minimum(red, blue) > 55)
        if mask.sum() < 25:
            raise RuntimeError("Shadow control cannot locate the unobstructed gauge")
        illumination[variant] = {
            "gauge_pixels_in_control": int(mask.sum()),
            "gauge_mean_rgb_intensity_with_post": float(np.mean(with_post[mask])),
            "gauge_mean_rgb_intensity_without_post": float(np.mean(without_post[mask])),
            "fraction_gauge_darkened_by_at_least_12": float(np.mean(
                (without_post[mask].mean(axis=1) - with_post[mask].mean(axis=1)) >= 12)),
        }
    report = dict(evidence_kind="native_local_mujoco", engine_version=mujoco.__version__,
                  platform=platform.platform(), machine=platform.machine(),
                  camera=dict(name="scene-cam", width=640, height=480, encoding="JPEG"),
                  time_basis="perf_counter wall seconds; mission clock in simulated hours",
                  repetitions=repetitions, shadow_control=illumination, trials=records)
    (out / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"Recorded {len(records)} local native trials in {out}")
    print(json.dumps(illumination, indent=2))
    expected = {"go": True, "hold": True, "forced": False, "hidden": False}
    return all(r["result"]["passed"] == expected[r["case"]] for r in records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "artifacts/results/local-mujoco")
    parser.add_argument("--repetitions", type=int, default=3)
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("repetitions must be positive")
    sys.exit(0 if asyncio.run(run_all(args.out, args.repetitions)) else 1)

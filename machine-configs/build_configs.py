"""Build ready-to-paste Viam configs from a shared, metre-based scene."""

import json
import math
from pathlib import Path

DEST = Path(__file__).resolve().parent
TEAM_MODULE = "hackathons:field-drone-mujoco"


def box(name, position, dimensions, color, fixed=True):
    # Both modules use full edge lengths: size times per-axis scale.
    return dict(name=name, type="cube", position=position, size=1,
                scale=dimensions, color=color, fixed=fixed)


def build(engine, lighting):
    family = f"viam-labs:{engine}-sim"
    model = lambda kind: f"{family}:{kind}"
    width, height = 640, 480
    fov_degrees = 42
    if engine == "isaac":
        # MuJoCo takes the vertical angle; Isaac applies its horizontal aperture.
        half_vertical = math.radians(fov_degrees) / 2
        fov_degrees = math.degrees(2 * math.atan(width / height * math.tan(half_vertical)))
    props = [
        box("home-pad", [0, 0, .005], [.27, .25, .01], [.10, .48, .31]),
        box("observation-pad", [.6, 0, .005], [.27, .25, .01], [.10, .31, .52]),
        box("water", [.34, .48, .003], [1.32, .35, .006], [.04, .47, .53]),
        box("opposite-bank", [.34, .69, .025], [1.32, .08, .05], [.25, .42, .22]),
        box("shade-post", [.42, .19, .145], [.045, .19, .29], [.52, .40, .26]),
        box("drone", [0, 0, .045], [.15, .11, .07], [.96, .52, .08], fixed=False),
        box("marker", [.60, .19, .07], [.09, .055, .14], [1, .01, .93], fixed=False),
    ]
    low = lighting == "shadow"
    direction = [1, 0, -.24] if low else [.18, .20, -1]
    lamp = dict(type="directional", position=[-1.30, .19, .52] if low else [0, -.10, 1.8],
                direction=direction, color=[.92, .92, .92], shadows=True)
    # Shared weak camera-side fill keeps occluded target faces distinguishable.
    fill = dict(type="directional", position=[.15, -1.1, .70], direction=[0, 1, -.45],
                color=[.23, .23, .23], shadows=False)
    light_settings = {"lights": [lamp, fill]}
    if engine == "mujoco":
        light_settings.update(headlight=0, reflections=False, shadows=True, shadow_size=2048)
    return {
        "modules": [
            {"type": "registry", "name": f"viam-labs_{engine}-sim", "module_id": family, "version": "latest"},
            {"type": "registry", "name": "hackathons_field-drone-mujoco",
             "module_id": TEAM_MODULE, "version": "latest"},
        ],
        "components": [
            {"name": "sim-world", "api": "rdk:component:generic", "model": model("world"),
             "attributes": {"real_time": True, "props": props, "lighting": light_settings}},
            {"name": "scene-cam", "api": "rdk:component:camera", "model": model("camera"),
             "frame": {"parent": "world", "translation": {"x": 300, "y": -1030, "z": 740}},
             "attributes": {"world": "sim-world", "target": [.30, .10, .045],
                            "width": width, "height": height, "fov_deg": fov_degrees}},
        ],
        "services": [
            {"name": "simjam-test", "api": "rdk:service:generic",
             "model": f"{TEAM_MODULE}:simjam-test",
             "attributes": {"world": "sim-world", "camera": "scene-cam",
                            "backend": engine, "lighting": lighting}},
        ],
    }


if __name__ == "__main__":
    for simulator in ("mujoco", "isaac"):
        for setting in ("default", "shadow"):
            filename = simulator + ("-shadow" if setting == "shadow" else "") + ".json"
            (DEST / filename).write_text(json.dumps(build(simulator, setting), indent=2) + "\n")

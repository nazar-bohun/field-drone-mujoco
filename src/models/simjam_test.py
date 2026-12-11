"""simjam-test: hydrogen-hybrid drone sampling mission.

`run` flies a hydrogen fuel-cell quadrotor in MuJoCo (thrust actuators, wind
drag, rotor power, PEM fuel cell, buffer battery; see h2sim.py) and replays the
flight into the judged Viam world by moving the `drone` prop with
`set_prop_pose`. Then it reads the prop back with `get_prop_pose` to confirm the
judged scene ends where the flight did.

Why two MuJoCo instances: viam-labs:mujoco-sim scene files can't carry
actuators, and the world has no force command, so the powered flight runs
inside this module and the judged world displays it using configurable
horizontal and vertical scales.

    {"command": "reset"}
    {"command": "run"}                                   # 3 g H2, calm, safe planner -> PASS
    {"command": "run", "h2_g": 1.3, "wind": 8, "planner": "naive"}   # -> FAIL (reserve)
    {"command": "status"}
"""

import asyncio
import math
import time
from typing import ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.generic import Generic as GenericComponent
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

from . import h2sim

LOGGER = getLogger(__name__)

PLANNERS = ("safe", "naive")


class SimJamTest(Generic, EasyResource):
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "h2-drone"), "simjam-test")

    world: GenericComponent
    last_result: Optional[dict] = None

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        attrs = struct_to_dict(config.attributes)
        return [str(attrs.get("world", "sim-world"))], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        attrs = struct_to_dict(config.attributes)
        self.world = dependencies[GenericComponent.get_resource_name(str(attrs.get("world", "sim-world")))]
        self.prop = str(attrs.get("drone_prop", "drone"))
        self.scale_xy = float(attrs.get("scale_xy", 0.01))
        self.scale_z = float(attrs.get("scale_z", 0.1))
        self.rest_z = float(attrs.get("drone_rest_z", 0.05))   # prop center height when sitting on the pad
        self.speedup = float(attrs.get("playback_speedup", 8.0))
        self.frame_dt = float(attrs.get("frame_dt_s", 0.25))  # simulated seconds between replayed poses
        self.defaults = {"h2_g": float(attrs.get("h2_g", 3.0)), "wind": float(attrs.get("wind", 0.0)),
                         "planner": str(attrs.get("planner", "safe")), "seed": int(attrs.get("seed", 1))}

    # ---------- mapping flight coordinates into the judged scene ----------
    def to_scene(self, p):
        return [p[0] * self.scale_xy, p[1] * self.scale_xy, self.rest_z + max(p[2] - 0.18, 0.0) * self.scale_z]

    async def place(self, pos, quat=(1, 0, 0, 0)):
        await self.world.do_command({"command": "set_prop_pose", "prop": self.prop,
                                     "position": [float(x) for x in pos],
                                     "orientation_wxyz": [float(x) for x in quat]})

    async def reset(self) -> dict:
        await self.world.do_command({"command": "reset"})
        await self.place(self.to_scene([0, 0, 0.18]))
        self.last_result = None
        return {"reset": True}

    async def run_task(self, args: Mapping[str, ValueTypes]) -> dict:
        h2_g = float(args.get("h2_g", self.defaults["h2_g"]))
        wind = float(args.get("wind", self.defaults["wind"]))
        planner = str(args.get("planner", self.defaults["planner"]))
        seed = int(args.get("seed", self.defaults["seed"]))
        fault_at = h2sim.validate_fc_fault_at_s(args.get("fc_fault_at_s"))
        replay = bool(args.get("replay", True))
        if planner not in PLANNERS:
            raise ValueError(f"planner must be one of {PLANNERS}")
        if not (0 <= h2_g <= 50 and 0 <= wind <= 15):
            raise ValueError("h2_g must be 0..50 grams and wind 0..15 m/s")

        await self.reset()
        frames = []
        every = max(1, round(self.frame_dt / 0.01))

        def observer(k, model, data):
            if k % every == 0:
                frames.append((data.qpos[0:3].tolist(), data.qpos[3:7].tolist()))

        # Physics runs in a worker thread so the module stays responsive.
        result = await asyncio.to_thread(h2sim.run, h2_g, wind, planner, seed, observer, fc_fault_at_s=fault_at)
        metrics = result["metrics"]
        checks = dict(result["checks"])

        if replay and frames:
            interval = self.frame_dt / self.speedup
            for pos, quat in frames:
                t0 = time.monotonic()
                scene = self.to_scene(pos)
                # Near the pad, show the prop level: a tilted box this close to the pad would
                # intersect it and MuJoCo's contact solver would fling the prop away.
                if scene[2] < self.rest_z + 0.03:
                    quat = [1.0, 0.0, 0.0, 0.0]
                await self.place(scene, quat)
                await asyncio.sleep(max(0.0, interval - (time.monotonic() - t0)))
        if metrics.get("fc_fault_triggered"):
            # Show the measured final pose even when the caller skips the animation.
            await self.place(self.to_scene(metrics["final_xyz"]), metrics["final_quat_wxyz"])
        if replay and frames:
            # Settle the prop at the measured final pose (level) so contact velocity can't carry it off.
            final = self.to_scene(metrics.get("final_xyz", frames[-1][0]))
            for _ in range(6):
                await self.place(final, [1.0, 0.0, 0.0, 0.0])
                await asyncio.sleep(0.08)

        # Independent read-back from the judged world.
        got = await self.world.do_command({"command": "get_prop_pose", "prop": self.prop})
        scene_xyz = got["pose"]["position"]
        on_pad = math.hypot(scene_xyz[0], scene_xyz[1]) <= 0.6 * self.scale_xy + 0.05
        metrics["scene_drone_xyz"] = [round(float(v), 4) for v in scene_xyz]
        metrics["scene_drone_on_pad"] = bool(on_pad)
        metrics["replayed_frames"] = len(frames) if replay else 0
        if metrics.get("decision") == "GO":
            # The judged world must end exactly where the physics ended (mapped to scene scale),
            # so a crash short of the pad can't show the drone parked at home.
            want = self.to_scene(metrics["final_xyz"])
            gap = math.dist([float(v) for v in scene_xyz[:2]], want[:2])
            metrics["scene_vs_flight_gap_m"] = round(gap, 4)
            checks["judged_scene_matches_flight"] = bool(gap <= 0.003)
        passed = all(checks.values())
        summary = result["summary"]
        if passed != result["passed"]:
            summary = ("FAIL" if not passed else "PASS") + summary[4:] + " | scene check: judged world does not match the flight"
        metrics["checks"] = {k: bool(v) for k, v in checks.items()}
        metrics["inputs"] = {"h2_g": h2_g, "wind": wind, "planner": planner, "seed": seed}
        if fault_at is not None:
            metrics["inputs"]["fc_fault_at_s"] = fault_at
        return {"passed": passed, "summary": summary, "metrics": _plain(metrics)}

    async def run(self, args: Mapping[str, ValueTypes]) -> dict:
        start = time.monotonic()
        try:
            result = await self.run_task(args)
        except Exception as e:
            LOGGER.exception("run_task failed")
            result = {"passed": False, "summary": f"run_task raised {type(e).__name__}: {e}", "metrics": {}}
        result.setdefault("metrics", {})["run_time_s"] = round(time.monotonic() - start, 2)
        self.last_result = result
        return result

    async def status(self) -> dict:
        return self.last_result or {"passed": None, "summary": "no run yet", "metrics": {}}

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None,
                         **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            return await self.reset()
        if cmd == "run":
            return await self.run(command)
        if cmd == "status":
            return await self.status()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run or status.")


def _plain(x):
    """Convert numpy scalars and lists so the result serialises as a protobuf Struct."""
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if hasattr(x, "item"):
        return x.item()
    return x

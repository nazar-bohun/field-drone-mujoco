"""Exercise the Viam service and native MuJoCo flight without a live machine."""
import asyncio
import json
from pathlib import Path

import pytest
from viam.components.generic import Generic
from viam.proto.app.robot import ComponentConfig
from viam.utils import dict_to_struct

from models.simjam_test import SimJamTest


class FakeWorld:
    def __init__(self):
        self.positions = []
        self.reads = 0
        self.read_override = None

    async def do_command(self, command):
        if command["command"] == "reset":
            self.positions.clear()
            return {}
        assert command["prop"] == "drone"
        if command["command"] == "set_prop_pose":
            assert len(command["orientation_wxyz"]) == 4
            self.positions.append(command["position"])
            return {}
        assert command["command"] == "get_prop_pose"
        self.reads += 1
        position = self.read_override or self.positions[-1]
        return {"pose": {"position": position}}


@pytest.fixture
def machine():
    path = Path(__file__).resolve().parents[1] / "machine-configs" / "mujoco.json"
    config = json.loads(path.read_text())
    service = next(s for s in config["services"] if s["name"] == "simjam-test")
    attrs = dict(service["attributes"], playback_speedup=1e6)
    resource = ComponentConfig(name=service["name"], attributes=dict_to_struct(attrs))
    world = FakeWorld()
    return SimJamTest.new(resource, {Generic.get_resource_name(attrs["world"]): world}), world


@pytest.mark.parametrize(
    "args,decision,passed,end_g,need_g,empty_at_s",
    [
        ({}, "GO", True, 2.1152, 1.318, None),
        ({"h2_g": 1.0}, "HOLD", True, 1.0, 1.318, None),
        ({"h2_g": 1.3, "wind": 8, "planner": "naive"}, "GO", False, 0.1685, 1.185, None),
        ({"h2_g": 1.3, "wind": 8}, "HOLD", True, 1.3, 3.272, None),
        ({"h2_g": 1.3, "wind": 8, "planner": "naive", "seed": 2}, "GO", False, 0.0, 1.185, 130.43),
    ],
    ids=["calm", "low-tank", "wind-naive", "wind-safe", "tank-empty"],
)
def test_judge_command(machine, args, decision, passed, end_g, need_g, empty_at_s):
    service, world = machine

    async def trial():
        result = await service.do_command({"command": "run", **args})
        assert result == await service.do_command({"command": "status"})
        assert result["passed"] is passed
        metrics = result["metrics"]
        assert metrics["decision"] == decision
        assert metrics["h2_end_g"] == end_g
        assert metrics["planned_need_g"] == need_g
        assert metrics.get("h2_out_at_s") == empty_at_s
        assert metrics["landed_on_pad"] and metrics["scene_drone_on_pad"]
        assert metrics["sampled"] == (decision == "GO")
        assert metrics["replayed_frames"] == len(world.positions) - 1
        assert world.reads == 1
        if decision == "GO":
            assert max(x for x, _, _ in world.positions) >= 0.595
            assert metrics["checks"]["hydrogen_reserve_kept"] is passed
        else:
            assert world.positions == [[0, 0, 0.045]]
        dict_to_struct(result)  # All values must cross Viam's protobuf boundary.
        assert await service.do_command({"command": "reset"}) == {"reset": True}
        assert (await service.do_command({"command": "status"}))["passed"] is None

    asyncio.run(trial())


def test_scene_readback_can_fail_a_successful_flight(machine):
    service, world = machine
    world.read_override = [0.6, 0, 0.045]
    result = asyncio.run(service.do_command({"command": "run"}))
    assert result["metrics"]["landed_on_pad"]
    assert result["metrics"]["checks"]["judged_scene_shows_drone_home"] is False
    assert result["passed"] is False


@pytest.mark.parametrize("seconds,on_pad", [(6, False), (134, True)])
def test_fault_command_places_measured_final_pose_without_animation(machine, seconds, on_pad):
    service, world = machine
    command = {"command": "run", "h2_g": 4.0, "wind": 8, "seed": 2,
               "fc_fault_at_s": seconds, "replay": False}
    result = asyncio.run(service.do_command(command))
    metrics = result["metrics"]
    assert result["passed"] is on_pad
    assert metrics["inputs"]["fc_fault_at_s"] == seconds
    assert metrics["checks"]["battery_never_empty"] is on_pad
    assert metrics["checks"]["judged_scene_shows_drone_home"] is on_pad
    assert metrics["landed_on_pad"] is on_pad
    assert metrics["replayed_frames"] == 0
    assert len(world.positions) == 2 and world.reads == 1
    assert world.positions[-1] == pytest.approx(service.to_scene(metrics["final_xyz"]))
    dict_to_struct(result)

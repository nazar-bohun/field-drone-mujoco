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
        self.orientations = []
        self.reads = 0
        self.read_override = None

    async def do_command(self, command):
        if command["command"] == "reset":
            self.positions.clear()
            self.orientations.clear()
            return {}
        assert command["prop"] == "drone"
        if command["command"] == "set_prop_pose":
            assert len(command["orientation_wxyz"]) == 4
            self.positions.append(command["position"])
            self.orientations.append(command["orientation_wxyz"])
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


RESERVE_FAILURE = {"hydrogen_reserve_kept"}
CRASH_FAILURES = {"returned_to_pad", "no_crash", "battery_never_empty"}


@pytest.mark.parametrize("args,decision,end_g,need_g,empty_at_s,failed", [
    pytest.param({}, "GO", 2.0125, 1.645, None, set(), id="calm"),
    pytest.param({"h2_g": 1.0}, "HOLD", 1.0, 1.645, None, set(), id="low-tank"),
    pytest.param({"h2_g": 1.3, "wind": 8, "planner": "naive"},
                 "HOLD", 1.3, 1.497, None, set(), id="wind-naive-hold"),
    pytest.param({"h2_g": 1.6, "wind": 8, "planner": "naive"},
                 "GO", 0.2097, 1.497, 130.37, RESERVE_FAILURE, id="wind-naive-empty"),
    pytest.param({"h2_g": 1.6, "wind": 8}, "HOLD", 1.6, 3.647, None, set(), id="wind-safe"),
    pytest.param({"h2_g": 1.6, "wind": 8, "planner": "naive", "seed": 2},
                 "GO", 0.2097, 1.497, 133.48, RESERVE_FAILURE | {"returned_to_pad"}, id="stopped-short"),
    pytest.param({"h2_g": 4, "wind": 8, "fc_fault_at_s": 5},
                 "GO", 3.9694, 3.647, None, CRASH_FAILURES, id="wind-outbound-fault"),
    pytest.param({"h2_g": 4, "wind": 8, "fc_fault_at_s": 100},
                 "GO", 3.0038, 3.647, None, set(), id="wind-return-fault"),
    pytest.param({"h2_g": 3, "fc_fault_at_s": 5},
                 "GO", 2.9694, 1.645, None, CRASH_FAILURES, id="calm-outbound-fault"),
])
def test_judge_command(machine, args, decision, end_g, need_g, empty_at_s, failed):
    service, world = machine

    async def trial():
        result = await service.do_command({"command": "run", **args})
        assert result == await service.do_command({"command": "status"})
        assert result["passed"] is (not failed)
        metrics = result["metrics"]
        assert {key for key, ok in metrics["checks"].items() if not ok} == failed
        assert metrics["decision"] == decision
        assert metrics["h2_end_g"] == end_g
        assert metrics["planned_need_g"] == need_g
        assert metrics.get("h2_out_at_s") == empty_at_s
        assert metrics["landed_on_pad"] is ("returned_to_pad" not in failed)
        # Only the windy outbound crash finishes outside the scene pad's readback radius.
        far_from_pad = args.get("wind") == 8 and args.get("fc_fault_at_s") == 5
        assert metrics["scene_drone_on_pad"] is (not far_from_pad)
        assert metrics["sampled"] == (decision == "GO")
        assert world.reads == 1
        if decision == "GO":
            n_frames = metrics["replayed_frames"]
            assert len(world.positions) == 1 + n_frames + int("fc_fault_at_s" in args) + 6
            assert max(x for x, _, _ in world.positions[1:1 + n_frames]) >= 0.595
            expected_final = service.to_scene(metrics["final_xyz"])
            for position in world.positions[-6:]:
                assert position == pytest.approx(expected_final)
            assert world.orientations[-6:] == [[1, 0, 0, 0]] * 6
            assert metrics["checks"]["hydrogen_reserve_kept"] is ("hydrogen_reserve_kept" not in failed)
            assert metrics["checks"]["judged_scene_matches_flight"] is True
            assert metrics["scene_vs_flight_gap_m"] <= 0.003
        else:
            assert metrics["replayed_frames"] == 0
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
    assert result["metrics"]["checks"]["judged_scene_matches_flight"] is False
    assert result["metrics"]["scene_vs_flight_gap_m"] > 0.003
    assert result["passed"] is False
    assert result["summary"].endswith(" | scene check: judged world does not match the flight")


def test_scene_readback_detects_a_crashed_drone_shown_on_the_pad(machine):
    service, world = machine
    world.read_override = [0, 0, 0.045]
    command = {"command": "run", "h2_g": 4, "wind": 8, "fc_fault_at_s": 5, "replay": False}
    result = asyncio.run(service.do_command(command))
    metrics = result["metrics"]
    assert metrics["crashed"] and not metrics["landed_on_pad"]
    assert metrics["scene_drone_on_pad"] is True
    assert metrics["scene_vs_flight_gap_m"] > 0.003
    assert metrics["checks"]["judged_scene_matches_flight"] is False
    assert result["passed"] is False


@pytest.mark.parametrize("seconds,on_pad", [(5, False), (100, True)])
def test_fault_command_places_measured_final_pose_without_animation(machine, seconds, on_pad):
    service, world = machine
    command = {"command": "run", "h2_g": 4.0, "wind": 8,
               "fc_fault_at_s": seconds, "replay": False}
    result = asyncio.run(service.do_command(command))
    metrics = result["metrics"]
    assert result["passed"] is on_pad
    assert metrics["inputs"]["fc_fault_at_s"] == seconds
    assert metrics["checks"]["battery_never_empty"] is on_pad
    assert metrics["checks"]["judged_scene_matches_flight"] is True
    assert metrics["scene_vs_flight_gap_m"] == 0
    assert metrics["scene_drone_on_pad"] is on_pad
    assert metrics["landed_on_pad"] is on_pad
    assert metrics["replayed_frames"] == 0
    assert len(world.positions) == 2 and world.reads == 1
    assert world.positions[-1] == pytest.approx(service.to_scene(metrics["final_xyz"]))
    assert world.orientations[-1] == pytest.approx(metrics["final_quat_wxyz"])
    dict_to_struct(result)

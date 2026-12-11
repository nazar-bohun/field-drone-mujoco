"""Check the 3D SCENE through its world state store API using local fakes."""
import asyncio
import base64
from contextlib import aclosing
import json
import math
from pathlib import Path

import pytest
from viam.components.generic import Generic as GenericComponent
from viam.proto.app.robot import ComponentConfig
from viam.proto.service.worldstatestore import TransformChangeType
from viam.services.generic import Generic as GenericService
from viam.utils import dict_to_struct

from visuals.src.models.scene_visuals import SceneVisuals, quad_parts, scenery


HOME = (0, 0, 0.045)
SIZE = (0.15, 0.11, 0.07)
BASE_PROPS = {"ground", "home-pad", "observation-pad", "water", "opposite-bank",
              "shade-post", "marker"}


class FakeWorld:
    position = HOME

    async def do_command(self, command):
        assert command == {"command": "get_prop_pose", "prop": "drone"}
        return {"pose": {"position": self.position}}


class FakeJudge:
    passed = None

    async def do_command(self, command):
        assert command == {"command": "status"}
        return {"passed": self.passed}


@pytest.fixture
def machine():
    path = Path(__file__).resolve().parents[1] / "machine-configs" / "mujoco.json"
    config = json.loads(path.read_text())
    service = next(s for s in config["services"] if s["name"] == "scene-visuals")
    attrs = dict(service["attributes"], poll_s=0)
    world, judge = FakeWorld(), FakeJudge()
    resource = ComponentConfig(name=service["name"], attributes=dict_to_struct(attrs))
    scene = SceneVisuals.new(resource, {
        GenericComponent.get_resource_name("sim-world"): world,
        GenericService.get_resource_name("simjam-test"): judge,
    })
    return scene, world, judge


async def snapshot(scene):
    transforms = [await scene.get_transform(uid) for uid in await scene.list_uuids()]
    return {t.reference_frame: t for t in transforms}


def test_airborne_scene_inventory(machine):
    scene, world, _ = machine
    world.position = (0.1, 0, 0.2)
    parts = quad_parts(world.position, SIZE, beacon_rgb=[1, 0.75, 0.1])
    landscape = scenery()
    ids = asyncio.run(scene.list_uuids())
    assert len(ids) == len(set(ids)) == len(BASE_PROPS) + len(landscape) + len(parts) + 1
    drawn = asyncio.run(snapshot(scene))
    expected_names = BASE_PROPS | {t.reference_frame for t in landscape + parts}
    assert drawn.keys() == expected_names | {"trail-00"}
    assert drawn["drone"].physical_object.mesh.mesh.startswith(b"ply\n")
    assert {f"drone-prop{rotor}-{blade}" for rotor in range(4) for blade in range(2)} <= drawn.keys()
    assert {"drone-fuelcell", "drone-fc-fins", "drone-tank", "drone-valve", "drone-shadow",
            "drone-altitude", "drone-status", "station", "wind-mast", "buoy", "pine0-trunk",
            "grass0", "path", "reed0", "ripple0", "pad-h0", "target-dot", "route-cruise"} <= drawn.keys()


def test_roll_tilts_the_rotor_hubs():
    center = (0, 0, 0.2)
    half_roll = math.radians(30) / 2
    rotations = [(1, 0, 0, 0), (math.cos(half_roll), math.sin(half_roll), 0, 0)]
    level, tilted = [
        {t.reference_frame: t.pose_in_observer_frame.pose.z for t in quad_parts(center, SIZE, q)}
        for q in rotations
    ]
    # The X2 hub is part of the mesh. Each blade transform is centered on its hub.
    assert tilted["drone"] == pytest.approx(level["drone"])
    for left, right in [("drone-prop0-0", "drone-prop1-0"), ("drone-prop3-0", "drone-prop2-0")]:
        assert level[left] == pytest.approx(level[right])
        assert tilted[left] < tilted["drone"] < tilted[right]


def test_drone_motion_streams_a_pose_field_update(machine):
    scene, world, _ = machine

    async def body_change():
        await scene.list_uuids()
        world.position = (0.12, 0, 0.2)
        async with aclosing(scene.stream_transform_changes()) as changes:
            async for change in changes:
                if change.transform.reference_frame == "drone":
                    return change

    change = asyncio.run(asyncio.wait_for(body_change(), timeout=2))
    assert change.change_type == TransformChangeType.TRANSFORM_CHANGE_TYPE_UPDATED
    assert "pose_in_observer_frame" in change.updated_fields.paths
    pose = change.transform.pose_in_observer_frame.pose
    assert (pose.x, pose.y, pose.z) == pytest.approx((120, 0, 200))


def test_new_takeoff_clears_the_previous_flight_trail(machine):
    scene, world, _ = machine

    async def trail_at(position):
        world.position = position
        drawn = await snapshot(scene)
        return {name: t.pose_in_observer_frame.pose for name, t in drawn.items()
                if name.startswith("trail-")}

    asyncio.run(trail_at((0, 0, 0.12)))
    first_flight = asyncio.run(trail_at((0.15, 0, 0.2)))
    assert first_flight.keys() == {"trail-00", "trail-01"}
    assert asyncio.run(trail_at(HOME)) == first_flight
    new_flight = asyncio.run(trail_at((0.02, 0, 0.1)))
    assert new_flight.keys() == {"trail-00"}
    assert (new_flight["trail-00"].x, new_flight["trail-00"].z) == pytest.approx((20, 100))


@pytest.mark.parametrize("passed", [True, False])
def test_grounded_drone_and_status_light_show_judge_verdict(machine, passed):
    scene, _, judge = machine
    judge.passed = passed
    drawn = asyncio.run(snapshot(scene))
    for name in ("drone", "drone-status"):
        red, green, _ = base64.b64decode(drawn[name].metadata["colors"])
        assert green > red if passed else red > green

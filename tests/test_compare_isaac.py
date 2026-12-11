"""Offline transport and evidence tests. No Viam account or machine is contacted."""
import asyncio
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
from textwrap import dedent
from types import SimpleNamespace
import zlib

import pytest
from viam.components.generic import Generic
from viam.proto.app.robot import ComponentConfig
from viam.utils import dict_to_struct

from tools import compare_isaac as runner


def part():
    config = json.loads((runner.ROOT / "machine-configs/isaac.json").read_text())
    return SimpleNamespace(robot=runner.ISAAC_MACHINE_ID, id=runner.ISAAC_PART_ID,
                           fqdn="comparison.example.viam.cloud", robot_config=config,
                           robot_config_json=None)


@pytest.mark.parametrize("field,value", [
    ("robot", "52cbdd6f-a3e3-4afb-bc62-3d3ca74fb567"),
    ("id", "different-part"),
    ("fqdn", "other-location.viam.cloud"),
])
def test_target_gate_refuses_wrong_machine_part_or_dial_address(field, value):
    target = part()
    dial_address = target.fqdn
    setattr(target, field, value)
    with pytest.raises(ValueError):
        runner.config_gate(target, dial_address)


def test_gate_uses_current_config_and_only_returns_models_and_fingerprint():
    target = part()
    assert set(runner.config_gate(target, target.fqdn)) == {"models", "components_sha256"}
    target.robot_config_json = json.dumps({"components": []})
    with pytest.raises(ValueError, match="models"):
        runner.config_gate(target, target.fqdn)
    target.robot_config_json = None
    target.robot_config["components"][1]["attributes"]["world"] = "other-world"
    with pytest.raises(ValueError, match="scene-cam"):
        runner.config_gate(target, target.fqdn)


class OfflineWorld:
    def __init__(self):
        self.position = [0, 0, .045]
        self.resets = 0

    async def do_command(self, command, *, timeout):
        action = command["command"]
        if action == "reset":
            self.resets += 1
            self.position = [0, 0, .045]
        elif action == "set_prop_pose":
            assert command["prop"] == "drone"
            self.position = list(command["position"])
        else:
            assert action == "get_prop_pose" and command["prop"] == "drone"
            return {"pose": {"position": list(self.position)}}
        return {}


def one_pixel_png(red):
    def chunk(name, data):
        return (struct.pack(">I", len(data)) + name + data +
                struct.pack(">I", zlib.crc32(name + data)))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", 1, 1, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(bytes([0, red, 0, 0]))) + chunk(b"IEND", b""))


class OfflineCamera:
    def __init__(self, world, stuck=False, settle_at_site=False):
        self.world = world
        self.stuck = stuck
        self.settle_at_site = settle_at_site

    async def get_images(self, *, timeout):
        red = 255 if not self.stuck and self.world.position[0] > .4 else 0
        if self.settle_at_site and self.world.position[0] > .4:
            self.world.position[2] = .05
        return [SimpleNamespace(mime_type="image/png", data=one_pixel_png(red))], None


def run_offline(folder, cases, *, repeats=1, stuck=False, settle_at_site=False):
    world = OfflineWorld()
    settings = {"world": "sim-world", "drone_prop": "drone", "drone_rest_z": .045, "scale_xy": .002,
                "scale_z": .05, "frame_dt_s": 2, "playback_speedup": 1e6}
    scene = runner.IsaacScene(world, OfflineCamera(world, stuck, settle_at_site), folder, settings)
    cfg = ComponentConfig(name="simjam-test", attributes=dict_to_struct(settings))
    service = runner.SimJamTest.new(cfg, {Generic.get_resource_name("sim-world"): scene})
    matched = asyncio.run(runner.collect(folder, scene, service, settings, {"offline_test": True}, repeats, cases))
    report = json.loads((folder / "report.json").read_text())
    assert world.resets == len(cases) * repeats * 2  # explicit reset plus the service's own run reset
    return matched, report


def test_genuine_service_collects_go_and_hold_in_rounds(tmp_path):
    matched, report = run_offline(tmp_path, runner.CASES[:2], repeats=2)
    assert matched and report["complete"] and report["all_matched"]
    assert report["all_site_heights_within_tolerance"] is True
    assert [t["case"] for t in report["trials"]] == ["calm-go", "low-hold"] * 2
    for trial in report["trials"]:
        expected = {"reset", "site", "final"} if trial["case"] == "calm-go" else {"reset", "final"}
        assert set(trial["frames"]) == expected
        assert trial["checks"]["matches_reference_physics"]
        assert trial["checks"]["direct_final_matches_flight"]
        assert trial["checks"]["direct_pad_status_matches_flight"]
        assert trial["checks"]["service_pad_status_matches_flight"]
        assert trial["service_result"]["metrics"]["scene_drone_on_pad"]
        for frame in trial["frames"].values():
            data = (tmp_path / frame["file"]).read_bytes()
            assert hashlib.sha256(data).hexdigest() == frame["sha256"]
            assert frame["bytes"] == len(data)
        if trial["case"] == "calm-go":
            site = trial["frames"]["site"]
            assert trial["site_height_parity"] is True
            assert site["pose_before_frame_m"][0] == pytest.approx(.6, abs=.015)
            assert site["height_difference_m"] == pytest.approx(site["pose_after_frame_m"][2] - site["target_scene_xyz_m"][2])
        else:
            assert trial["site_height_parity"] is None


def test_unchanged_site_image_is_an_unmatched_replay(tmp_path):
    matched, report = run_offline(tmp_path, runner.CASES[:1], stuck=True)
    assert report["complete"] and not matched
    trial = report["trials"][0]
    assert trial["service_result"]["passed"] and trial["checks"]["site_observed"]
    assert not trial["checks"]["site_image_changed"]


def test_height_change_during_camera_capture_is_separate_from_judge_and_xy(tmp_path):
    matched, report = run_offline(tmp_path, runner.CASES[:1], settle_at_site=True)
    trial = report["trials"][0]
    site = trial["frames"]["site"]
    assert matched and trial["checks"]["site_observed"] and trial["service_result"]["passed"]
    assert not trial["site_height_parity"] and not report["all_site_heights_within_tolerance"]
    assert site["height_before_within_tolerance"] and not site["height_after_within_tolerance"]
    assert site["height_after_error_m"] == pytest.approx(.05 - .336)


def test_isolated_judge_sources_reproduce_all_nine_offline(tmp_path):
    runner.stage_judge_sources(tmp_path)
    result_dir = tmp_path / "results"
    result_dir.mkdir()
    # Preload the verified package in a fresh interpreter just as the live worker does.
    # The unchanged SDK service drives the offline world and camera in all nine cases.
    program = dedent("""\
        import runpy, sys
        from pathlib import Path
        stage, root, results = map(Path, sys.argv[1:])
        sys.path.insert(0, str(stage))
        from models import simjam_test
        sys.path.insert(0, str(root))
        helpers = runpy.run_path(str(root / "tests/test_compare_isaac.py"))
        runner = helpers["runner"]
        assert runner.source_hashes(runner.SimJamTest) == runner.JUDGE_HASHES
        matched, report = helpers["run_offline"](results, runner.CASES)
        assert matched and report["judge_source_commit"] == runner.JUDGE_COMMIT
        assert report["source_sha256"] == runner.JUDGE_HASHES
        assert len(report["trials"]) == 9
        for trial in report["trials"]:
            expected = report["baselines"][trial["case"]]["judge_expectation"]
            assert trial["service_result"]["passed"] == expected["passed"]
            if expected["decision"] == "GO":
                assert trial["checks"]["judged_scene_matches_flight"]
                assert trial["checks"]["direct_final_matches_flight"]
        crash = next(t for t in report["trials"] if t["case"] == "wind-early-fault")
        assert crash["service_result"]["metrics"]["scene_drone_on_pad"] is False
        assert crash["service_result"]["metrics"]["scene_vs_flight_gap_m"] == 0
    """)
    subprocess.run([sys.executable, "-B", "-c", program, str(tmp_path), str(runner.ROOT), str(result_dir)], check=True)


def test_verified_part_worker_receives_only_validated_host_metadata(tmp_path, monkeypatch):
    target = part()
    args = SimpleNamespace(address=target.fqdn, machine_id=target.robot, part_id=target.id,
                           output=tmp_path / "new", repeats=1, frame_dt_s=1)
    monkeypatch.setenv("VIAM_ISAAC_API_KEY_ID", "offline")
    monkeypatch.setenv("VIAM_ISAAC_API_KEY", "offline-secret")

    class MismatchedRun:
        returncode = 2

        async def communicate(self, payload):
            inputs, host = json.loads(payload)
            assert host["verified_fqdn"] == inputs["address"] == target.fqdn
            assert host["machine_id"] == target.robot and host["part_id"] == target.id
            assert b"offline-secret" not in payload

    async def spawn(*argv, **kwargs):
        staged = Path(argv[-2]) / "models"
        for name, digest in runner.JUDGE_HASHES.items():
            assert hashlib.sha256((staged / name).read_bytes()).hexdigest() == digest
        return MismatchedRun()

    monkeypatch.setattr(asyncio, "create_subprocess_exec", spawn)
    assert not asyncio.run(runner.run(args, verified_part=target))

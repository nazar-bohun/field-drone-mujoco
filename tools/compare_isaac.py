"""Replay HydroDrone's nine MuJoCo judge cases in the separate Viam Isaac scene.

Run from the repository's Python environment. The two VIAM_ISAAC_API_KEY*
environment variables must belong to the comparison machine. The tool verifies
the part/FQDN and simulator models before sending any world command.
"""
import argparse
import asyncio
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from textwrap import dedent
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from models import h2sim
from models.simjam_test import SimJamTest, _plain
from viam.app.viam_client import ViamClient
from viam.components.camera import Camera
from viam.components.generic import Generic as World
from viam.proto.app.robot import ComponentConfig
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.utils import dict_to_struct

JUDGE_COMMIT = "a3357c2c17e1c9abf41bb305bb88cf9ced9aca88"
JUDGE_HASHES = {
    "h2power.py": "b3badb64bc6533437fe04ae2cc9f450cbd7baca0923b67d01dbf133fbd57e771",
    "h2sim.py": "03383cba57819d040d6b094e161d0fd6d4891ec3710ecc3bb874a9152ff6ecff",
    "simjam_test.py": "2726506bc29d4d59e7d2d1aeb1bcce63b60073e0ce210bcbaf3d9d4e273f8bac",
}

ISAAC_MACHINE_ID = "e3881122-15c8-43e7-89a6-e80ff09d7f26"
ISAAC_PART_ID = "c710a13a-21b3-4d16-893b-8413c478d79a"
MODELS = {"sim-world": "viam-labs:isaac-sim:world", "scene-cam": "viam-labs:isaac-sim:camera"}


@dataclass(frozen=True)
class JudgeCase:
    name: str
    inputs: dict
    decision: str
    h2_end_g: float
    planned_need_g: float
    failed_checks: tuple = ()
    h2_out_at_s: float | None = None

    @property
    def passed(self):
        return not self.failed_checks


CRASH_CHECKS = ("returned_to_pad", "no_crash", "battery_never_empty")
CASES = [
    JudgeCase("calm-go", {}, "GO", 2.0125, 1.645),
    JudgeCase("low-hold", {"h2_g": 1.0}, "HOLD", 1.0, 1.645),
    JudgeCase("wind-naive-hold", {"h2_g": 1.3, "wind": 8, "planner": "naive"}, "HOLD", 1.3, 1.497),
    JudgeCase("wind-naive", {"h2_g": 1.6, "wind": 8, "planner": "naive"}, "GO", 0.2097, 1.497,
              ("hydrogen_reserve_kept",), 130.37),
    JudgeCase("wind-safe", {"h2_g": 1.6, "wind": 8}, "HOLD", 1.6, 3.647),
    JudgeCase("wind-naive-empty", {"h2_g": 1.6, "wind": 8, "planner": "naive", "seed": 2},
              "GO", 0.2097, 1.497, ("returned_to_pad", "hydrogen_reserve_kept"), 133.48),
    JudgeCase("wind-early-fault", {"h2_g": 4, "wind": 8, "fc_fault_at_s": 5}, "GO", 3.9694, 3.647, CRASH_CHECKS),
    JudgeCase("wind-late-fault", {"h2_g": 4, "wind": 8, "fc_fault_at_s": 100}, "GO", 3.0038, 3.647),
    JudgeCase("calm-early-fault", {"h2_g": 3, "fc_fault_at_s": 5}, "GO", 2.9694, 1.645, CRASH_CHECKS),
]


def utcnow():
    return datetime.now(timezone.utc).isoformat()


def save_report(folder, report):
    tmp = folder / "report.tmp"
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(folder / "report.json")


def target_gate(machine_id, part_id):
    if (machine_id, part_id) != (ISAAC_MACHINE_ID, ISAAC_PART_ID):
        raise ValueError("This runner is restricted to the authorized Isaac comparison machine and part")


def config_gate(part, address):
    target_gate(part.robot, part.id)
    if not address.endswith(".viam.cloud") or address != part.fqdn:
        raise ValueError("Use the exact TLS FQDN reported for the Isaac part")
    cfg = json.loads(part.robot_config_json) if part.robot_config_json else (part.robot_config or {})
    entries = {c["name"]: c for c in cfg.get("components", [])}
    if any(entries.get(n, {}).get("model") != m for n, m in MODELS.items()):
        raise ValueError("Isaac world and camera models must be configured on the expected resources")
    if entries["scene-cam"].get("attributes", {}).get("world") != "sim-world":
        raise ValueError("scene-cam must refer to sim-world")
    props = entries["sim-world"].get("attributes", {}).get("props", [])
    if not any(p.get("name") == "drone" for p in props):
        raise ValueError("The Isaac world has no configured drone prop")
    config_hash = hashlib.sha256(json.dumps(entries, sort_keys=True).encode()).hexdigest()
    return {"models": MODELS, "components_sha256": config_hash}


def read_xyz(reply):
    xyz = [float(x) for x in reply["pose"]["position"]]
    if len(xyz) != 3 or not all(math.isfinite(x) for x in xyz):
        raise ValueError("Invalid Isaac world pose")
    return xyz


class IsaacScene:
    """Forward service calls to the real world and observe the first site crossing."""
    def __init__(self, world, camera, folder, settings):
        self.world, self.camera, self.folder = world, camera, folder
        self.site = [300.0 * settings["scale_xy"], 0.0,
                     settings["drone_rest_z"] + (6.0 - 0.18) * settings["scale_z"]]
        self.frames = {}
        self.stem = ""

    async def pose(self):
        return read_xyz(await self.world.do_command({"command": "get_prop_pose", "prop": "drone"}, timeout=12))

    async def snapshot(self, phase):
        pose = await self.pose()
        # Discard one cached frame after changing pose. Check for a new capture
        # timestamp when the camera exposes one. Store the exact encoded bytes.
        _, prev = await self.camera.get_images(timeout=12)
        stamp = prev.captured_at if prev and prev.HasField("captured_at") else None
        for attempt in range(8):
            await asyncio.sleep(0.15)
            images, meta = await self.camera.get_images(timeout=12)
            current = meta.captured_at if meta and meta.HasField("captured_at") else None
            timed = (stamp is not None and stamp.ToNanoseconds() > 0 and
                     current is not None and current.ToNanoseconds() > 0)
            advanced = current.ToNanoseconds() > stamp.ToNanoseconds() if timed else None
            if advanced is False and attempt < 7:
                continue
            for frame in images:
                data = bytes(frame.data)
                if frame.mime_type == "image/jpeg" and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"):
                    suffix = "jpg"
                elif frame.mime_type == "image/png" and data.startswith(b"\x89PNG\r\n\x1a\n"):
                    suffix = "png"
                else:
                    continue
                filename = f"{self.stem}-{phase}.{suffix}"
                (self.folder / filename).write_bytes(data)
                self.frames[phase] = {"file": filename, "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                                      "pose_before_frame_m": pose, "pose_after_frame_m": await self.pose(),
                                      "received_utc": utcnow(), "capture_timestamp_advanced": advanced,
                                      "captured_utc": current.ToJsonString() if current and current.ToNanoseconds() > 0 else None}
                return
            raise ValueError("Isaac camera returned no encoded color image")
        raise RuntimeError("Isaac camera did not advance after the pose observation")

    async def do_command(self, command):
        action = command["command"]
        if action != "reset" and (action not in ("get_prop_pose", "set_prop_pose") or command.get("prop") != "drone"):
            raise ValueError("Unexpected replay command")
        result = await self.world.do_command(command, timeout=15)
        if action == "set_prop_pose" and "site" not in self.frames:
            xyz = command["position"]
            if math.dist(xyz[:2], self.site[:2]) <= 0.015 and abs(xyz[2] - self.site[2]) <= 0.05:
                await self.snapshot("site")
        return result


def pinned_checks(case, result):
    metrics = result["metrics"]
    empty = metrics.get("h2_out_at_s")
    checks = result.get("checks", metrics.get("checks", {}))
    failed = {name for name, passed in checks.items() if not passed}
    return {
        "decision": metrics.get("decision") == case.decision,
        "verdict": result.get("passed") is case.passed,
        "hydrogen_remaining": math.isclose(metrics.get("h2_end_g", -1), case.h2_end_g, abs_tol=0.001),
        "planner_need": math.isclose(metrics.get("planned_need_g", -1), case.planned_need_g, abs_tol=0.0005),
        "tank_empty_time": empty is None if case.h2_out_at_s is None else
                           empty is not None and math.isclose(empty, case.h2_out_at_s, abs_tol=0.05),
        "failed_checks": failed == set(case.failed_checks),
        "sample": metrics.get("sampled") is (case.decision == "GO"),
        "physical_model_home": metrics.get("landed_on_pad") is ("returned_to_pad" not in case.failed_checks),
    }


def source_hashes(service_class):
    service_source = Path(sys.modules[service_class.__module__].__file__)
    sources = (Path(h2sim.h2power.__file__), Path(h2sim.__file__), service_source)
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}


async def collect(folder, scene, service, settings, host, repeats, cases=CASES):
    sources = source_hashes(type(service))
    report = {
        "started_utc": utcnow(), "target": host, "repeats": repeats, "render_settings": settings,
        "flight_physics": "local MuJoCo " + h2sim.mujoco.__version__,
        "remote_measurements": "Isaac world prop poses and color camera frames during replay",
        "site_observation": "First replay pose commanded near the site. Expected and measured height are recorded separately.",
        "service_location": "local process bound to remote Viam world",
        "source_sha256": sources, "judge_source_commit": JUDGE_COMMIT if sources == JUDGE_HASHES else None,
        "matched_definition": "Judge outcomes, local flight metrics, scene XY and camera checks. Site height parity is reported separately.",
        "baselines": {}, "trials": [], "complete": False,
    }
    save_report(folder, report)
    for case in cases:
        name, args = case.name, case.inputs
        baseline = await asyncio.to_thread(h2sim.run, **args)
        reference = _plain({"passed": baseline["passed"], "metrics": baseline["metrics"],
                            "checks": baseline["checks"]})
        expected = {"decision": case.decision, "passed": case.passed, "h2_end_g": case.h2_end_g,
                    "planned_need_g": case.planned_need_g, "h2_out_at_s": case.h2_out_at_s,
                    "failed_checks": list(case.failed_checks)}
        report["baselines"][name] = {"inputs": args, "judge_expectation": expected, "local_mujoco": reference}
        save_report(folder, report)
        if not all(pinned_checks(case, reference).values()):
            raise ValueError(f"Local MuJoCo baseline differs from pinned judge expectations for {name}")
    for repeat in range(1, repeats + 1):
        for case in cases:
            name, args = case.name, case.inputs
            reference = report["baselines"][name]["local_mujoco"]
            scene.stem, scene.frames = f"{name}-{repeat}", {}
            started = time.monotonic()
            trial = {"case": name, "repeat": repeat, "inputs": args, "started_utc": utcnow(), "complete": False}
            report["trials"].append(trial)
            save_report(folder, report)
            try:
                reset = await service.do_command({"command": "reset"})
                if reset.get("reset") is not True:
                    raise RuntimeError("Isaac reset was not confirmed")
                await scene.snapshot("reset")
                result = await service.do_command({"command": "run", **args, "replay": True})
                trial["service_result"] = result
                if "decision" not in result.get("metrics", {}):
                    raise RuntimeError("Service run failed before returning physics metrics")
                await scene.snapshot("final")
                frames = scene.frames
                measured = result["metrics"]
                p = frames["final"]["pose_after_frame_m"]
                home_limit = 0.6 * settings["scale_xy"] + 0.05
                physics_xy = reference["metrics"].get("final_xyz", [0, 0])[:2]
                expected_xy = [value * settings["scale_xy"] for value in physics_xy]
                expected_on_pad = math.hypot(*expected_xy) <= home_limit
                checks = pinned_checks(case, result)
                checks.update({
                    "matches_reference_physics": all(measured.get(k) == v for k, v in reference["metrics"].items()),
                    "reset_at_home": math.hypot(*frames["reset"]["pose_before_frame_m"][:2]) <= home_limit,
                    "direct_final_matches_flight": math.dist(p[:2], expected_xy) <= 0.003,
                    "direct_pad_status_matches_flight": (math.hypot(*p[:2]) <= home_limit) == expected_on_pad,
                    "service_pad_status_matches_flight": measured.get("scene_drone_on_pad") is expected_on_pad,
                    "status_matches": await service.do_command({"command": "status"}) == result,
                })
                if case.decision == "GO":
                    checks["judged_scene_matches_flight"] = measured["checks"].get("judged_scene_matches_flight") is True
                    trial["site_height_parity"] = None
                    if "site" in frames:
                        site = frames["site"]
                        site["target_scene_xyz_m"] = scene.site
                        site["height_tolerance_m"] = 0.05
                        differences = [site[f"pose_{when}_frame_m"][2] - scene.site[2] for when in ("before", "after")]
                        site["height_difference_m"] = differences[1]
                        for when, error in zip(("before", "after"), differences):
                            site[f"height_{when}_error_m"] = error
                            site[f"height_{when}_within_tolerance"] = abs(error) <= site["height_tolerance_m"] + 1e-12
                        trial["site_height_parity"] = all(site[f"height_{w}_within_tolerance"] for w in ("before", "after"))
                    checks["world_replay_observed"] = measured.get("replayed_frames", 0) > 0 and "site" in frames
                    checks["site_observed"] = "site" in frames and all(
                        math.dist(frames["site"][key][:2], scene.site[:2]) <= 0.05
                        for key in ("pose_before_frame_m", "pose_after_frame_m"))
                    checks["site_image_changed"] = "site" in frames and frames["site"]["sha256"] != frames["reset"]["sha256"]
                else:
                    trial["site_height_parity"] = None
                    checks["stayed_home"] = measured.get("replayed_frames") == 0 and "site" not in frames
                trial.update(checks=checks, matched=all(checks.values()), complete=True)
            finally:
                trial.update(elapsed_wall_s=round(time.monotonic() - started, 3), frames=scene.frames)
                save_report(folder, report)
            print(f"{scene.stem}: matched={trial['matched']}; {result['summary']}", flush=True)
    report["complete"] = True
    report["all_matched"] = all(t["matched"] for t in report["trials"])
    site_parities = [t["site_height_parity"] for t in report["trials"]
                     if report["baselines"][t["case"]]["judge_expectation"]["decision"] == "GO"]
    report["all_site_heights_within_tolerance"] = None
    if False in site_parities:
        report["all_site_heights_within_tolerance"] = False
    elif site_parities and None not in site_parities:
        report["all_site_heights_within_tolerance"] = True
    save_report(folder, report)
    return report["all_matched"]


def stage_judge_sources(folder):
    """Load exact judge bytes in a clean worker, allowing the SDK to register the class once."""
    package = folder / "models"
    package.mkdir()
    (package / "__init__.py").touch()
    for name, expected in JUDGE_HASHES.items():
        relative = Path("src/models") / name
        checkout = ROOT / relative
        source = checkout.read_bytes() if checkout.is_file() else b""
        if hashlib.sha256(source).hexdigest() != expected:
            source = subprocess.check_output(["git", "show", f"{JUDGE_COMMIT}:{relative}"], cwd=ROOT)
        if hashlib.sha256(source).hexdigest() != expected:
            raise RuntimeError(f"Cannot reproduce judge source {name} at {JUDGE_COMMIT}")
        (package / name).write_bytes(source)


async def run(args, *, verified_part=None):
    """Allow a signed-in fleet reader to supply the part when the operator key only controls the robot."""
    target_gate(args.machine_id, args.part_id)
    if args.output.exists():
        raise ValueError("Choose a new output directory")
    key_id, key = (os.environ[n] for n in ("VIAM_ISAAC_API_KEY_ID", "VIAM_ISAAC_API_KEY"))
    if verified_part is None:
        cloud = await ViamClient.create_from_dial_options(DialOptions.with_api_key(api_key_id=key_id, api_key=key))
        try:
            verified_part = await cloud.app_client.get_robot_part(args.part_id)
        finally:
            cloud.close()
    host = config_gate(verified_part, args.address)
    host.update(verified_fqdn=verified_part.fqdn, machine_id=verified_part.robot, part_id=verified_part.id)
    # The SDK rejects a second registration of the same model. A clean
    # interpreter imports only the verified sources, including for fleet callers
    # that already imported the working-tree service. No secrets enter argv.
    with TemporaryDirectory(prefix="hydrodrone-judge-") as temporary:
        stage_judge_sources(Path(temporary))
        worker = dedent("""\
            import sys
            sys.path.insert(0, sys.argv[1])
            from models import simjam_test
            sys.path.insert(0, sys.argv[2])
            from tools.compare_isaac import _worker_main
            _worker_main()
        """)
        process = await asyncio.create_subprocess_exec(sys.executable, "-B", "-c", worker, temporary, str(ROOT),
                                                       stdin=asyncio.subprocess.PIPE)
        payload = {"address": args.address, "machine_id": args.machine_id, "part_id": args.part_id,
                   "output": str(args.output.resolve()), "frame_dt_s": args.frame_dt_s, "repeats": args.repeats}
        try:
            await process.communicate(json.dumps([payload, host]).encode())
        finally:
            if process.returncode is None:
                process.terminate()
                await process.wait()
        if process.returncode == 2:
            return False
        if process.returncode:
            raise RuntimeError(f"Pinned comparison worker failed with exit code {process.returncode}")
        return True


async def _run_pinned(args, host):
    target_gate(args.machine_id, args.part_id)
    target_gate(host["machine_id"], host["part_id"])
    if not args.address.endswith(".viam.cloud") or args.address != host.pop("verified_fqdn", None):
        raise ValueError("Worker address differs from the verified Isaac part TLS FQDN")
    if source_hashes(SimJamTest) != JUDGE_HASHES:
        raise RuntimeError("Worker did not import the three pinned judge sources")
    key_id, key = (os.environ[n] for n in ("VIAM_ISAAC_API_KEY_ID", "VIAM_ISAAC_API_KEY"))
    robot = await RobotClient.at_address(args.address, RobotClient.Options.with_api_key(api_key_id=key_id, api_key=key))
    try:
        meta = await robot.get_cloud_metadata()
        target_gate(meta.machine_id, meta.machine_part_id)
        available = {m.model for m in await robot.get_models_from_modules()}
        if not set(MODELS.values()).issubset(available):
            raise ValueError("Live machine does not advertise the Isaac adapter models")
        world = World.from_robot(robot, "sim-world")
        camera = Camera.from_robot(robot, "scene-cam")
        settings = {"world": "sim-world", "drone_prop": "drone", "drone_rest_z": 0.045, "scale_xy": 0.002,
                    "scale_z": 0.05, "frame_dt_s": args.frame_dt_s, "playback_speedup": 15.0}
        host.update(machine_id=meta.machine_id, part_id=meta.machine_part_id)
        scene = IsaacScene(world, camera, args.output, settings)
        cfg = ComponentConfig(name="simjam-test", attributes=dict_to_struct(settings))
        service = SimJamTest.new(cfg, {World.get_resource_name("sim-world"): scene})
        args.output.mkdir(parents=True, exist_ok=False)
        return await collect(args.output, scene, service, settings, host, args.repeats)
    finally:
        await robot.close()


def _worker_main():
    args, host = json.load(sys.stdin)
    args["output"] = Path(args["output"])
    raise SystemExit(0 if asyncio.run(_run_pinned(SimpleNamespace(**args), host)) else 2)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--address", required=True, help="exact Isaac machine part TLS FQDN")
    p.add_argument("--machine-id", required=True)
    p.add_argument("--part-id", required=True)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--frame-dt-s", type=float, default=1.0, help="render interval; physics keeps its 0.01 s timestep")
    args = p.parse_args()
    if args.repeats < 1 or not 0 < args.frame_dt_s <= 2:
        p.error("positive repeats and a frame interval in (0, 2] are required")
    raise SystemExit(0 if asyncio.run(run(args)) else 1)

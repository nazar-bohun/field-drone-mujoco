"""Check the SDK service contract with simulated RPC responses, without a machine."""

import base64
import hashlib
from io import BytesIO
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

from PIL import Image, ImageDraw
from tools.viam_trials import collect

try:
    from viam.components.camera import Camera
    from viam.components.generic import Generic as World
    from viam.media.video import CameraMimeType, NamedImage
    from viam.proto.app.robot import ComponentConfig
    from viam.proto.common import ResponseMetadata
    from viam.utils import dict_to_struct, struct_to_dict
    from src.models.simjam_test import SimJamTest
except ModuleNotFoundError as exc:
    if exc.name != "viam":
        raise
    SimJamTest = None


@unittest.skipIf(SimJamTest is None, "install the pinned Viam SDK for the service contract check")
class ServiceContract(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.points = {}

        async def world_call(command, **kwargs):
            if command["command"] == "reset":
                self.points.clear()
                return {}
            prop = command["prop"]
            if command["command"] == "set_prop_pose":
                self.points[prop] = command["position"]
            return {"pose": {"position": self.points[prop]}}

        async def rgb_read(**kwargs):
            pixels = Image.new("RGB", (80, 60))
            if self.points["marker"][0] < 1:
                ImageDraw.Draw(pixels).rectangle((50, 25, 62, 36), fill=(255, 0, 255))
            buffer = BytesIO()
            pixels.save(buffer, "JPEG", quality=95)
            return [NamedImage("color", buffer.getvalue(), CameraMimeType.JPEG)], ResponseMetadata()

        resources = {
            World.get_resource_name("sim-world"): AsyncMock(do_command=world_call),
            Camera.get_resource_name("scene-cam"): AsyncMock(get_images=rgb_read),
        }
        config = ComponentConfig(name="simjam-test", attributes=dict_to_struct({"backend": "mujoco"}))
        self.service = SimJamTest.new(config, resources)
        sleeper = patch("src.models.simjam_test.asyncio.sleep", new=AsyncMock())
        sleeper.start()
        self.addCleanup(sleeper.stop)

    async def test_reset_observations_verdict_and_persisted_frame(self):
        for case, verdict, phase in (("go", True, "site"), ("hold", True, "home"),
                                     ("forced", False, "site"), ("hidden", False, "site")):
            receipt = await self.service.do_command({"command": "reset", "case": case})
            self.assertTrue(receipt["reset"])
            result = await self.service.do_command({"command": "run"})
            self.assertEqual(result["passed"], verdict)
            self.assertEqual(result["case"], case)
            self.assertNotIn("infrastructure_error", result)
            # SDK responses must survive the same protobuf boundary as a real DoCommand.
            struct_to_dict(dict_to_struct(result))
            self.assertEqual(await self.service.do_command({"command": "status"}), result)
            evidence = await self.service.do_command({"command": "evidence", "phase": phase,
                                                       "run_id": result["run_id"]})
            self.assertEqual(hashlib.sha256(base64.b64decode(evidence["data"])).hexdigest(),
                             result["evidence"][phase + "_sha256"])
        await self.service.do_command({"command": "reset"})
        with self.assertRaises(ValueError):
            await self.service.do_command({"command": "evidence", "phase": "home", "run_id": result["run_id"]})

    async def test_camera_error_is_distinct_from_intentional_negative_trial(self):
        self.service.scene.camera.get_images = AsyncMock(side_effect=TimeoutError("no frame"))
        result = await self.service.do_command({"command": "run", "case": "hidden"})
        self.assertFalse(result["passed"])
        self.assertTrue(result["infrastructure_error"])

    async def test_week_preserves_current_run_and_its_camera_evidence(self):
        for backend in ("mujoco", "isaac"):
            self.service.backend = backend
            await self.service.do_command({"command": "reset", "case": "go"})
            idle = await self.service.do_command({"command": "status"})
            await self.service.do_command({"command": "week"})
            self.assertTrue(self.service.ready)
            self.assertEqual(await self.service.do_command({"command": "status"}), idle)
            result = await self.service.do_command({"command": "run"})
            request = {"command": "evidence", "phase": "site", "run_id": result["run_id"]}
            before = await self.service.do_command(request)
            week = struct_to_dict(dict_to_struct(await self.service.do_command({"command": "week"})))
            self.assertEqual(week["backend"], backend)
            cp = week["sunless_checkpoints"]
            self.assertEqual((cp["416"]["recording_hours"], cp["400"]["recording_hours"]), (168, 160))
            model = week["equal_mass_comparison"]
            self.assertEqual((model["battery"]["week"]["recording_hours"],
                              model["hybrid"]["week"]["recording_hours"]), (160, 168))
            self.assertEqual(await self.service.do_command(request), before)
            self.assertEqual(await self.service.do_command({"command": "status"}), result)

    async def test_collector_reports_incorrect_week_without_completing(self):
        async def bad_week(command):
            self.assertEqual(command, {"command": "week"})
            answer = await self.service.do_command(command)
            answer["sunless_checkpoints"]["416"]["recording_hours"] = 167
            return answer

        with TemporaryDirectory() as temp:
            folder = Path(temp) / "baseline"
            args = SimpleNamespace(engine="mujoco", output=folder, repeats=1, lighting="default",
                                   host="fixture", engine_version="fixture", module_version="fixture")
            with self.assertRaisesRegex(RuntimeError, "416_wh_checkpoint"):
                await collect(args, bad_week, "fixture")
            self.assertFalse(json.loads((folder / "report.json").read_text())["complete"])
            self.assertFalse(json.loads((folder / "week.json").read_text())["checks"]["416_wh_checkpoint"])

    async def test_shadow_run_collects_only_camera_trials(self):
        self.service.lighting = "shadow"
        commands = []
        async def call(command):
            commands.append(command["command"])
            return await self.service.do_command(command)
        with TemporaryDirectory() as temp:
            folder = Path(temp) / "shadow"
            args = SimpleNamespace(engine="mujoco", output=folder, repeats=1, lighting="shadow",
                                   host="fixture", engine_version="fixture", module_version="fixture")
            self.assertTrue(await collect(args, call, "fixture"))
            self.assertNotIn("week", commands)
            self.assertFalse((folder / "week.json").exists())

    async def test_repeat_runner_evidence_and_comparison(self):
        # Both endpoints below are explicit in-process test doubles.
        pose = self.service.scene.pose
        async def measured_with_site_offset():
            x, y, z = await pose()
            return (x + 0.02 if x == 0.6 else x, y, z)
        self.service.scene.pose = measured_with_site_offset
        with TemporaryDirectory() as temp:
            root = Path(temp)
            for engine in ("mujoco", "isaac"):
                self.service.backend = engine
                self.service.lighting = "default"
                args = SimpleNamespace(engine=engine, output=root / engine, repeats=3,
                                       lighting="default", host="test fixture", engine_version="fixture",
                                       module_version="fixture")
                self.assertTrue(await collect(args, self.service.do_command, "fixture-" + engine))
                week = json.loads((args.output / "week.json").read_text())
                self.assertTrue(all(week["checks"].values()))
                self.assertEqual(week["result"]["backend"], engine)
                self.assertEqual(week["result"]["equal_mass_comparison"]["extra_observation_hours"], 8)
                args.lighting = self.service.lighting = "shadow"
                args.output = root / (engine + "-shadow")
                hide_first = engine == "mujoco"
                async def under_shadow(command):
                    nonlocal hide_first
                    reply = await self.service.do_command(command)
                    if command["command"] == "reset" and hide_first:
                        await self.service.scene._place("marker", (3, 1.8, 0.07))
                        hide_first = False
                    return reply
                self.assertTrue(await collect(args, under_shadow, "fixture-" + engine))
            command = [sys.executable, "tools/compare.py", "--mujoco", str(root / "mujoco"),
                       "--isaac", str(root / "isaac"), "--mujoco-shadow", str(root / "mujoco-shadow"),
                       "--isaac-shadow", str(root / "isaac-shadow"), "--output", str(root / "report.md")]
            subprocess.run(command, check=True, capture_output=True)
            table = (root / "report.md").read_text()
            self.assertIn("3/3", table)
            self.assertIn("![mujoco GO site camera](mujoco/go-1-site.jpg)", table)
            self.assertIn("![isaac GO site camera](isaac-shadow/go-1-site.jpg)", table)
            self.assertIn("![mujoco GO site camera](mujoco-shadow/go-2-site.jpg)", table)
            self.assertIn("| 416 Wh at site | 168 | 168 |", table)
            self.assertIn("| 400 Wh at site | 160 | 160 |", table)
            self.assertIn("| Battery only, 2 kg power system | 160 | 160 |", table)
            self.assertIn("| Hydrogen hybrid, 2 kg power system | 168 | 168 |", table)
            self.assertIn("sampling and home pads", table)
            self.assertIn("| go | mujoco | 3/3 | GO | 1 | 10.0 | 2.00 |", table)
            shadow_file = root / "isaac-shadow" / "report.json"
            original_shadow = shadow_file.read_text()
            other_host = json.loads(original_shadow)
            other_host["machine"] = "another-isaac-machine"
            shadow_file.write_text(json.dumps(other_host))
            self.assertIn(b"shadow report differs from baseline", subprocess.run(command, capture_output=True).stderr)
            shadow_file.write_text(original_shadow)
            receipt_path = root / "isaac" / "week.json"
            original = receipt_path.read_text()
            for field in ("source", "machine", "host", "module_version", "engine_version"):
                with self.subTest(wrong_parent_field=field):
                    receipt = json.loads(original)
                    receipt[field] = "other"
                    receipt_path.write_text(json.dumps(receipt))
                    broken = subprocess.run(command, capture_output=True)
                    self.assertNotEqual(broken.returncode, 0)
                    self.assertIn(f"week receipt {field}".encode(), broken.stderr)
            receipt = json.loads(original)
            receipt["result"]["sunless_checkpoints"]["416"]["recording_hours"] = 1
            receipt_path.write_text(json.dumps(receipt))
            self.assertIn(b"recomputed checks", subprocess.run(command, capture_output=True).stderr)
            receipt = json.loads(original)
            receipt["result"]["backend"] = "mujoco"
            receipt_path.write_text(json.dumps(receipt))
            self.assertIn(b"recomputed checks", subprocess.run(command, capture_output=True).stderr)
            receipt = json.loads(original)
            receipt["result"]["equal_mass_comparison"]["assumptions"]["net_stack_efficiency"] = 0.75
            receipt_path.write_text(json.dumps(receipt))
            self.assertIn(b"inputs or outputs differ", subprocess.run(command, capture_output=True).stderr)
            receipt_path.unlink()
            self.assertIn(b"declared week receipt", subprocess.run(command, capture_output=True).stderr)
            receipt_path.write_text(original)
            # Previously recorded baselines have no reference to a week receipt.
            old_file = root / "mujoco" / "report.json"
            old_report = json.loads(old_file.read_text())
            del old_report["week_file"]
            old_file.write_text(json.dumps(old_report))
            (old_file.parent / "week.json").unlink()
            subprocess.run(command, check=True, capture_output=True)
            self.assertIn("mujoco has no seven-day receipt", (root / "report.md").read_text())
            (root / "mujoco" / "go-1-site.jpg").write_bytes(b"corrupted")
            broken = subprocess.run(command, capture_output=True)
            self.assertNotEqual(broken.returncode, 0)
            self.assertIn(b"frame does not match", broken.stderr)

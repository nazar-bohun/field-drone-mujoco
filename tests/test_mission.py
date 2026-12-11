import unittest
from io import BytesIO

from PIL import Image, ImageDraw
from src.mission import HOME, SITE, marker_observation, reset_scene, run_mission


def jpeg(color="gray", marker=True, single=False):
    image = Image.new("RGB", (240, 180), color)
    draw = ImageDraw.Draw(image)
    if marker:
        draw.rectangle((150, 80, 150 if single else 165, 80 if single else 95),
                       fill=(245, 12, 220))
    stream = BytesIO()
    image.save(stream, "JPEG", quality=92)
    return stream.getvalue()


class StubScene:
    def __init__(self):
        self.bad_site = False
        self.bad_home = False
        self.moves = []

    async def reset(self, hidden=False):
        self.hidden = hidden
        self.xyz = HOME
        self.moves.clear()

    async def move(self, position):
        self.moves.append(position)
        if (position == SITE and self.bad_site) or (position == HOME and self.bad_home):
            self.xyz = (1.3, 0, 0.045)
        else:
            self.xyz = position

    async def pose(self):
        return self.xyz

    async def capture(self):
        return jpeg(marker=not self.hidden)


class TestMission(unittest.IsolatedAsyncioTestCase):
    async def test_all_cases_and_reset_repeatability(self):
        scene = StubScene()
        for case, go, passed, samples, remaining in [
            ("go", True, True, 1, 10), ("hold", False, True, 0, 30),
            ("forced", True, False, 1, 0), ("hidden", True, False, 0, 10),
            ("go", True, True, 1, 10),
        ]:
            with self.subTest(case=case):
                reset = await reset_scene(scene, case)
                self.assertEqual((reset["samples"], reset["clock_h"]), (0, 0))
                captures = {}
                result = await run_mission(scene, case, captures.__setitem__)
                self.assertEqual(result["decision"], "GO" if go else "HOLD")
                self.assertEqual(result["passed"], passed)
                self.assertEqual(result["metrics"]["samples"], samples)
                self.assertEqual(result["metrics"]["reserve_wh"], remaining)
                self.assertEqual(result["metrics"]["home_error_m"], 0.0)
                self.assertEqual(scene.moves, [SITE, HOME] if go else [])
                self.assertEqual(set(captures), {"site", "home"} if go else {"home"})
                self.assertEqual("temperature_c" in result["metrics"], bool(samples))
                if case == "forced":
                    self.assertFalse(result["checks"]["reserve_met"])
                if case == "hidden":
                    self.assertFalse(result["checks"]["gauge_seen"])
                    self.assertTrue(result["checks"]["site_pose_verified"])

    async def test_missed_site_or_return_fails(self):
        for phase in ("site", "home"):
            scene = StubScene()
            await reset_scene(scene)
            setattr(scene, "bad_" + phase, True)
            result = await run_mission(scene)
            self.assertFalse(result["passed"])
            self.assertEqual(result["metrics"]["samples"], int(phase == "home"))
            self.assertGreater(result["metrics"][phase + "_error_m"], 0.05)

    async def test_drift_during_exposure_loses_sample(self):
        class Drift(StubScene):
            async def capture(self):
                data = await super().capture()
                if self.xyz == SITE:
                    self.xyz = HOME
                return data
        scene = Drift()
        await reset_scene(scene)
        r = await run_mission(scene)
        self.assertFalse(r["passed"])
        self.assertEqual(r["metrics"]["samples"], 0)

    def test_gauge_rejects_color_noise_and_invalid_frames(self):
        for sample in (jpeg("magenta", marker=False), jpeg(single=True), jpeg("red", False),
                       b"wrong camera"):
            self.assertFalse(marker_observation(sample)["visible"])
        self.assertTrue(marker_observation(jpeg())["visible"])

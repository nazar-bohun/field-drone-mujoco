"""Shared Sim Jam test. The scene supplies measured poses and camera JPEGs.

Transfers are scripted. The magenta gauge represents a fixed, fictional
18.5 °C calibration target. A valid observation is a detection at the measured
site pose; this program does not infer physical temperature from a camera.
"""
from collections import deque
from hashlib import sha256
from io import BytesIO
import math
import time
from typing import Protocol, Tuple

from PIL import Image, UnidentifiedImageError
from src.energy import Store

Pose = Tuple[float, float, float]
HOME = (0.0, 0.0, 0.045)
SITE = (0.6, 0.0, 0.045)
CASES = ("go", "hold", "forced", "hidden")
TOLERANCE_M = 0.05
REQUIRED_RESERVE_WH = 10.0
GAUGE_C = 18.5


class Scene(Protocol):
    async def reset(self, hidden: bool = False) -> None: ...
    async def move(self, position: Pose) -> None: ...
    async def pose(self) -> Pose: ...
    async def capture(self) -> bytes: ...


def case_store(case):
    if case not in CASES:
        raise ValueError(f"unknown case {case!r}; choose from {', '.join(CASES)}")
    cell_wh = 30.0 if case in ("go", "hidden") else 20.0
    return Store(10.0, cell_wh, 10.0, 100.0, 50.0, 10.0)


def marker_observation(jpeg):
    """Find one compact magenta patch, rejecting stray pixels and full-frame tints.

    For comparable thresholds across camera resolutions, measure the connected
    area after resizing the frame to at most 320 by 240. Return measured area
    even on a miss to help diagnose lighting and framing.
    """
    try:
        with Image.open(BytesIO(jpeg)) as source:
            if source.format != "JPEG":
                raise ValueError("expected JPEG camera frame")
            source.thumbnail((320, 240))
            rgb = source.convert("RGB")
    except (OSError, ValueError, UnidentifiedImageError) as err:
        return {"visible": False, "pixels": 0, "reason": f"invalid camera image: {err}"}

    width, height = rgb.size
    mask = bytearray(width * height)
    pixels = rgb.load()
    for y in range(height):
        for x in range(width):
            red, green, blue = pixels[x, y]
            weaker_channel = min(red, blue)
            mask[y * width + x] = (weaker_channel >= 50 and weaker_channel > 1.5 * green + 12
                                   and weaker_channel > 0.46 * max(red, blue))
    minimum = max(9, math.ceil(width * height * 0.00015))
    maximum = width * height * 0.25
    largest, detected = 0, 0
    for i in range(len(mask)):
        if not mask[i]:
            continue
        mask[i] = 0
        active = deque([i])
        x_min, x_max, y_min, y_max = width, 0, height, 0
        count = 0
        while active:
            j = active.popleft()
            y, x = divmod(j, width)
            x_min, x_max = min(x_min, x), max(x_max, x)
            y_min, y_max = min(y_min, y), max(y_max, y)
            count += 1
            for neighbor in (j - 1 if x else -1, j + 1 if x + 1 < width else -1,
                             j - width, j + width):
                if 0 <= neighbor < len(mask) and mask[neighbor]:
                    mask[neighbor] = 0
                    active.append(neighbor)
        largest = max(largest, count)
        w, h = x_max - x_min + 1, y_max - y_min + 1
        if minimum <= count <= maximum and min(w, h) >= 3 and count >= 0.30 * w * h:
            detected = max(detected, count)
    return {"visible": bool(detected), "pixels": detected or largest,
            "reason": "detected" if detected else "no compact magenta gauge"}


def measured_pose(values):
    p = tuple(float(axis) for axis in values)
    if len(p) != 3 or not all(map(math.isfinite, p)):
        raise ValueError("scene pose must contain three finite coordinates in metres")
    return p


async def reset_scene(scene: Scene, case="go"):
    start = case_store(case)
    await scene.reset(hidden=case == "hidden")
    position = measured_pose(await scene.pose())
    error = math.dist(position, HOME)
    if error > TOLERANCE_M:
        raise ValueError(f"reset readback {error:.3f} m from home")
    return {"case": case, "samples": 0, "clock_h": 0.0, "reserve_wh": start.available_wh,
            "battery_wh": start.battery_wh, "cell_wh": start.cell_wh, "home_error_m": error}


def score(initial_wh, decision, observations, final_store):
    """Judge the observed trial independently of the controller and fault flag."""
    must_go = initial_wh >= 10.0 + 10.0 + 10.0 + REQUIRED_RESERVE_WH
    at_home = math.dist(observations["home_pose"], HOME) <= TOLERANCE_M
    checks = {
        "started_at_home": math.dist(observations["initial_pose"], HOME) <= TOLERANCE_M,
        "decision_matches_budget": (decision == "GO") == must_go,
        "ended_at_home": at_home,
        "reserve_met": final_store.available_wh + 1e-8 >= REQUIRED_RESERVE_WH,
        "home_camera_readable": observations["home_camera_readable"],
    }
    sites = observations["site_poses"]
    if must_go:
        checks.update({
            "site_pose_verified": len(sites) == 2 and all(
                math.dist(p, SITE) <= TOLERANCE_M for p in sites),
            "gauge_seen": observations["marker"]["visible"],
            "sample_recorded": observations["samples"] == 1,
            "trip_energy_accounted": math.isclose(initial_wh - final_store.available_wh, 30.0),
        })
    else:
        checks.update({"stayed_home": not sites and at_home,
                       "no_remote_sample": observations["samples"] == 0,
                       "budget_preserved": math.isclose(initial_wh, final_store.available_wh)})
    return checks


async def run_mission(scene: Scene, case="go", on_frame=None):
    """Run one trial after reset_scene. on_frame(phase, bytes) archives actual JPEGs."""
    started = time.perf_counter()
    initial = case_store(case)
    store = initial
    initial_pose = measured_pose(await scene.pose())
    observations = {"initial_pose": initial_pose, "site_poses": [], "samples": 0,
                    "marker": {"visible": False, "pixels": 0, "reason": "no visit"}}
    evidence = {}
    clock_h = 0.0

    async def capture(phase):
        jpeg = await scene.capture()
        if not isinstance(jpeg, (bytes, bytearray)):
            raise TypeError("scene capture must return JPEG bytes")
        jpeg = bytes(jpeg)
        evidence[phase + "_sha256"] = sha256(jpeg).hexdigest()
        if on_frame is not None:
            on_frame(phase, jpeg)
        return marker_observation(jpeg)

    # Each transfer is modeled at 100 W for 0.1 h. Sampling costs 10 W for 1 h.
    legs = ((100.0, 0.1), (10.0, 1.0), (100.0, 0.1))
    forecast = initial
    for power, duration in legs:
        forecast = forecast.supply(power, hours=duration)
        if forecast is None:
            break
    departure_allowed = forecast is not None and forecast.available_wh >= REQUIRED_RESERVE_WH
    decision = "GO" if departure_allowed or case == "forced" else "HOLD"
    if decision == "GO":
        for step, (power, duration) in enumerate(legs):
            store = store.supply(power, hours=duration)
            if store is None:
                raise ValueError("power system cannot supply this scripted phase")
            clock_h += duration
            if step == 0:
                await scene.move(SITE)
            elif step == 1:
                before = measured_pose(await scene.pose())
                observations["marker"] = await capture("site")
                after = measured_pose(await scene.pose())
                observations["site_poses"] = [before, after]
                if (observations["marker"]["visible"] and
                        all(math.dist(p, SITE) <= TOLERANCE_M for p in (before, after))):
                    observations["samples"] = 1
            else:
                await scene.move(HOME)

    observations["home_pose"] = measured_pose(await scene.pose())
    home_frame = await capture("home")
    observations["home_camera_readable"] = not home_frame["reason"].startswith("invalid camera image")
    checks = score(initial.available_wh, decision, observations, store)
    samples = observations["samples"]
    metrics = {"samples": samples, "reserve_wh": store.available_wh,
               "initial_wh": initial.available_wh,
               "battery_wh": store.battery_wh, "cell_wh": store.cell_wh,
               "elapsed_s": time.perf_counter() - started, "clock_h": clock_h,
               "home_error_m": math.dist(observations["home_pose"], HOME),
               "marker_pixels": observations["marker"]["pixels"]}
    if samples:
        metrics["temperature_c"] = GAUGE_C
    if observations["site_poses"]:
        metrics["site_error_m"] = max(math.dist(p, SITE) for p in observations["site_poses"])
    passed = all(checks.values())
    failures = ", ".join(key for key, ok in checks.items() if not ok)
    summary = f"{decision}, {samples} sample(s), {store.available_wh:g} Wh remaining."
    if not passed:
        summary += f" Failed checks: {failures}."
    return {"passed": passed, "case": case, "decision": decision, "summary": summary,
            "checks": checks, "metrics": metrics, "evidence": evidence,
            "observations": observations}

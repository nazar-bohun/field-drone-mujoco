"""Validate the recorded Isaac poses, clock, native result and source artifacts."""
from pathlib import Path
import argparse
import hashlib
import json
import math
from pxr import Usd

def inspect(folder):
    result = json.loads((folder / "result.json").read_text())
    receipt = json.loads((folder / "receipt.json").read_text())
    path = folder / "flight.usda"
    assert hashlib.sha256(path.read_bytes()).hexdigest() == receipt["stage_sha256"]
    scene = Usd.Stage.Open(str(path))
    craft = scene.GetPrimAtPath("/World/Aircraft")
    translation = craft.GetAttribute("xformOp:translate")
    rotation = craft.GetAttribute("xformOp:orient")
    times = translation.GetTimeSamples()
    assert times == rotation.GetTimeSamples() and len(times) >= 2
    xyz = [tuple(map(float, translation.Get(stamp))) for stamp in times]
    assert all(math.isfinite(val) for p in xyz for val in p)
    quats = [rotation.Get(stamp) for stamp in times]
    norm_error = max(abs(math.hypot(q.GetReal(), *q.GetImaginary()) - 1) for q in quats)
    assert norm_error < 1e-4
    recorded_s = scene.GetEndTimeCode() / scene.GetTimeCodesPerSecond()
    native_s = result["backend"]["physics_elapsed_s"]
    ticks = result["backend"]["physics_steps"]
    dt = result["backend"]["physics_dt_s"]
    assert abs(recorded_s - native_s) <= max(0.01, dt)
    target = result.get("site_distance_m", 0)
    maximum = max(p[2] for p in xyz)
    min_site_distance = min(math.hypot(x-target,y) for x,y,z in xyz)
    error = math.hypot(xyz[-1][0],xyz[-1][1])
    values = dict(pose_samples=len(times), max_quaternion_norm_error=norm_error,
                  seconds_from_usd=recorded_s, seconds_from_engine=native_s,
                  seconds_from_steps=ticks*dt, native_clock_delta_s=native_s - ticks*dt, final_xyz_m=xyz[-1],
                  max_z_m=maximum, max_x_m=max(p[0] for p in xyz), horizontal_error_from_usd_m=error,
                  minimum_horizontal_site_distance_m=min_site_distance)
    if "horizontal_pad_error_m" in result:
        assert abs(error-result["horizontal_pad_error_m"])<.01
        values["ground_contact_final_trace"] = bool(result["trace"][-1]["contact"])
    if result.get("completed") and target>0:
        assert abs(target-300.0)<1e-9 and min_site_distance<1 and error<.6
        phases = {p["phase"]:p["t_s"] for p in result["phase_events"]}
        rate = scene.GetTimeCodesPerSecond()
        positions = [pos for frame,pos in zip(times,xyz) if phases["on site"] < frame/rate < phases["return"]]
        assert positions and values["ground_contact_final_trace"]
        center = (target, 0., xyz[0][2] + result["target_height_m"])
        station_error = max(math.dist(pos, center) for pos in positions)
        assert station_error < 1.
        values.update(on_site_usd_pose_count=len(positions), on_site_max_3d_error_m=station_error)
    return values

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path);args=p.parse_args()
    result=inspect(args.folder)
    (args.folder/'stage-audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(result)

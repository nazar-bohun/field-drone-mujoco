"""Compare measured native flight results from a matched MuJoCo and Isaac experiment."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def compare(local, remote, release, expected_part):
    mujoco = json.loads(local.read_text())
    isaac = json.loads((remote / "result.json").read_text())
    receipt = json.loads((remote / "receipt.json").read_text())
    build = json.loads(release.read_text())
    if "MuJoCo" not in mujoco["backend"]["engine"] or "PhysX" not in isaac["backend"]["engine"]:
        raise ValueError("Expected independent MuJoCo and PhysX integrations")
    if not expected_part or receipt.get("part_id", receipt.get("part")) != expected_part:
        raise ValueError("Unexpected Isaac machine part")
    if mujoco["profile"] != isaac["profile"] or mujoco["dt_s"] != isaac["dt_s"]:
        raise ValueError("Profile or physics step differs between the two engines")
    for data in (isaac, mujoco):
        if not math.isclose(data["takeoff_mass_kg"], 3.0) or data["wind_m_s"] != 0:
            raise ValueError("Expected calm air and 3 kg at launch")
        if not math.isclose(data["profile"]["full_h2_g"], data["tank_remaining_g"] + data["h2_used_g"]):
            raise ValueError("Tank mass balance failed")
        for k, value in receipt["profile"].items():
            if data["profile"].get(k) != value:
                raise ValueError("Receipt does not match the flown profile")
        steps = data["backend"]["physics_steps"]
        if not math.isclose(steps * data["dt_s"], data["time_s"], rel_tol=1e-7, abs_tol=data["dt_s"]):
            raise ValueError("Flight clock disagrees with the native step count")
    stage = remote / "flight.usda"
    if not stage.is_file() or hashlib.sha256(stage.read_bytes()).hexdigest() != receipt["stage_sha256"]:
        raise ValueError("USD trajectory does not match the hosted receipt")

    fields = ("completed", "end_reason", "airborne_s", "measured_hover_band_s", "observed_on_site_s",
              "site_distance_m", "sample_observed_s", "sample_xyz_m", "maximum_altitude_m",
              "mean_hover_bus_w", "peak_bus_w", "h2_used_g", "tank_remaining_g", "minimum_battery_soc",
              "landing_trigger", "landing_vertical_velocity_m_s", "horizontal_pad_error_m", "reserve_met")
    engines = {n: {k: d[k] for k in fields if k in d} | {"backend": d["backend"]}
               for n, d in (("MuJoCo", mujoco), ("Isaac", isaac))}
    t_m, t_i = mujoco["airborne_s"], isaac["airborne_s"]
    return {"mission_profile": receipt["profile"], "physics_step_s": isaac["dt_s"],
            "both_completed_mission": bool(isaac["completed"] and mujoco["completed"]),
            "isaac_minus_mujoco_airborne_s": t_i - t_m if t_i is not None and t_m is not None else None,
            "engines": engines, "private_module_version": build["version"],
            "build_files_sha256": build["files"], "stage_sha256": receipt["stage_sha256"],
            "mujoco_report_sha256": hashlib.sha256(local.read_bytes()).hexdigest(),
            "isaac_report_sha256": hashlib.sha256((remote / "result.json").read_bytes()).hexdigest()}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mujoco", required=True, type=Path)
    p.add_argument("--isaac-folder", required=True, type=Path)
    p.add_argument("--release", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--expected-part", required=True, help="Expected Viam part or published receipt alias")
    args = p.parse_args()
    result = compare(args.mujoco, args.isaac_folder, args.release, args.expected_part)
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: result[k] for k in ("both_completed_mission", "isaac_minus_mujoco_airborne_s")}))

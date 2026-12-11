"""Run one lighting condition on an actual Viam machine, saving measured evidence."""

import argparse
import asyncio
import base64
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

EXPECTED = {
    "go": ("GO", 1, 10, True),
    "hold": ("HOLD", 0, 30, True),
    "forced": ("GO", 1, 0, False),
    "hidden": ("GO", 0, 10, False),
}


def matches_trial(case, lighting, result):
    metrics, checks = result.get("metrics", {}), result.get("checks", {})
    if not checks or result.get("infrastructure_error") or result.get("case") != case:
        return False
    if not all(checks.get(name) for name in ("started_at_home", "ended_at_home", "home_camera_readable")):
        return False
    if case != "hold" and metrics.get("site_error_m", float("inf")) > 0.05:
        return False
    expected = EXPECTED[case]
    actual = (result["decision"], metrics["samples"], metrics["reserve_wh"], result["passed"])
    if lighting == "shadow":
        # A missed gauge at the correct pose is a valid measured sensitivity outcome.
        return (actual == expected or
                (actual == ("GO", 0, 10, False) and checks.get("gauge_seen") is False
                 and all(v for k, v in checks.items() if k not in ("sample_recorded", "gauge_seen"))))
    if case == "hidden" and (checks.get("gauge_seen") is not False or checks.get("site_pose_verified") is not True):
        return False
    if case == "forced" and (checks.get("decision_matches_budget") is not False or checks.get("reserve_met") is not False):
        return False
    return actual == expected


def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def check_week(result, engine):
    """Check the host result against the physical budgets stated in the README."""
    checkpoints = result.get("sunless_checkpoints", {})
    equal_mass = result.get("equal_mass_comparison", {})
    checks = {"expected_backend": result.get("backend") == engine,
              "default_lighting": result.get("lighting") == "default"}
    for wh, hours in (("416", 168), ("400", 160)):
        week = checkpoints.get(wh, {})
        checks[wh + "_wh_checkpoint"] = (
            week.get("recording_hours") == hours and week.get("missed_hours") == 168 - hours
            and week.get("final_wh") == 20 and week.get("returned_with_reserve") is True)
    for design, hours in (("battery", 160), ("hybrid", 168)):
        system = equal_mass.get(design, {})
        week = system.get("week", {})
        checks[design + "_at_equal_mass"] = (
            system.get("total_power_system_kg") == 2 and week.get("recording_hours") == hours
            and week.get("returned_with_reserve") is True)
    checks["hybrid_adds_eight_hours"] = equal_mass.get("extra_observation_hours") == 8
    return checks


async def cli_call(binary, part, command):
    process = await asyncio.create_subprocess_exec(
        binary, "machines", "part", "run", "--part=" + part, "--component=simjam-test",
        "--method=DoCommand", "--data=" + json.dumps({"command": command}),
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
    )
    try:
        stdout, stderr = await asyncio.wait_for(process.communicate(), timeout=120)
    except asyncio.TimeoutError:
        process.kill()
        await process.wait()
        raise RuntimeError("Viam CLI timed out")
    if process.returncode:
        raise RuntimeError(f"Viam CLI exited {process.returncode}: {stderr.decode(errors='replace')[:600]}")
    return json.loads(stdout)["result"]


async def collect(args, call, machine):
    folder = args.output
    folder.mkdir(parents=True, exist_ok=False)
    report = {
        "source": "viam_live", "engine": args.engine, "lighting": args.lighting,
        "host": args.host, "engine_version": args.engine_version, "module_version": args.module_version,
        "machine": machine, "started_utc": datetime.now(timezone.utc).isoformat(),
        "trials": [], "complete": False,
    }
    write_json(folder / "report.json", report)
    if args.lighting == "default":
        week = await call({"command": "week"})
        checks = check_week(week, args.engine)
        write_json(folder / "week.json", {
            "source": report["source"], "machine": machine, "host": args.host,
            "module_version": args.module_version, "engine_version": args.engine_version,
            "received_utc": datetime.now(timezone.utc).isoformat(),
            "result": week, "checks": checks,
        })
        if not all(checks.values()):
            failed = ", ".join(key for key, ok in checks.items() if not ok)
            raise RuntimeError(f"Seven-day model verification failed: {failed}. See week.json.")
        report["week_file"] = "week.json"
        write_json(folder / "report.json", report)
    cases = ["go"] if args.lighting == "shadow" else list(EXPECTED)
    for case in cases:
        for repeat in range(1, args.repeats + 1):
            stem = f"{case}-{repeat}"
            receipt = await call({"command": "reset", "case": case})
            if not receipt.get("reset") or receipt.get("metrics", {}).get("case") != case:
                raise RuntimeError(f"{stem}: reset was not confirmed")
            result = await call({"command": "run"})
            if (result.get("backend"), result.get("lighting")) != (args.engine, args.lighting):
                raise RuntimeError(f"{stem}: engine or lighting on machine differs from selection")
            if await call({"command": "status"}) != result:
                raise RuntimeError(f"{stem}: status differs from most recent run")
            record = {"case": case, "repeat": repeat, "reset": receipt, "result": result,
                      "frames": {}, "matches_test": matches_trial(case, args.lighting, result)}
            report["trials"].append(record)
            write_json(folder / "report.json", report)
            for phase in (["home"] if case == "hold" else ["site", "home"]):
                evidence = await call({"command": "evidence", "phase": phase, "run_id": result["run_id"]})
                data = base64.b64decode(evidence["data"], validate=True)
                if (evidence["run_id"] != result["run_id"] or evidence["phase"] != phase or
                        sha256(data).hexdigest() != result["evidence"][phase + "_sha256"]):
                    raise RuntimeError(f"{stem}: {phase} frame does not match the scored capture")
                filename = f"{stem}-{phase}.jpg"
                (folder / filename).write_bytes(data)
                record["frames"][phase] = filename
            write_json(folder / "report.json", report)
            print(f"{stem}  {result['summary']}", flush=True)
    report["complete"] = True
    write_json(folder / "report.json", report)
    return all(trial["matches_test"] for trial in report["trials"])


async def run(args):
    if args.part_id:
        async def call(command):
            return await cli_call(args.viam, args.part_id, command)
        return await collect(args, call, args.part_id)
    from viam.robot.client import RobotClient
    from viam.services.generic import Generic

    needed = ("VIAM_MACHINE_ADDRESS", "VIAM_API_KEY_ID", "VIAM_API_KEY")
    if not all(os.environ.get(key) for key in needed):
        raise ValueError("Use --part-id with an authenticated CLI, or set " + ", ".join(needed))
    address, key_id, key = (os.environ[key] for key in needed)
    options = RobotClient.Options.with_api_key(api_key=key, api_key_id=key_id)
    machine = await RobotClient.at_address(address, options)
    try:
        service = Generic.from_robot(machine, "simjam-test")

        async def call(command):
            return await service.do_command(command, timeout=90)
        return await collect(args, call, address)
    finally:
        await machine.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", required=True, choices=["mujoco", "isaac"])
    parser.add_argument("--lighting", choices=["default", "shadow"], default="default")
    parser.add_argument("--host", required=True, help="actual simulator host or Viam cloud GPU")
    parser.add_argument("--engine-version", required=True, help="installed simulator registry version")
    parser.add_argument("--module-version", required=True, help="installed mission module version")
    parser.add_argument("--part-id", help="use an authenticated Viam CLI instead of SDK credentials")
    parser.add_argument("--viam", default="viam", help="path to authenticated CLI executable")
    parser.add_argument("--repeats", default=3, type=int)
    parser.add_argument("--output", required=True, type=Path, help="new evidence directory")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    return 0 if asyncio.run(run(args)) else 1


if __name__ == "__main__":
    sys.exit(main())

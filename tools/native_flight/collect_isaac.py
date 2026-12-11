"""Run the private HydroDrone service on its separate Viam part using the signed-in Viam CLI."""
import argparse
import base64
import hashlib
import json
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
from functools import partial

TARGET_FIELDS = ("organization", "location", "machine", "part")


def command(target, action, **kwargs):
    data = {"name": "native-flight", "command": {"command": action, **kwargs}}
    args = ["viam", "machines", "part", "run", *(f"--{k}={v}" for k, v in target.items()),
            "--method=viam.service.generic.v1.GenericService.DoCommand", "--data", json.dumps(data)]
    for attempt in range(3):
        try:
            proc = subprocess.run(args, text=True, capture_output=True, timeout=45)
            if proc.returncode:
                raise RuntimeError(proc.stderr.strip() or "Viam command failed")
            return json.loads(proc.stdout)["result"]
        except (subprocess.TimeoutExpired, RuntimeError):
            if attempt == 2:
                raise
            time.sleep(2)


def collect_stage(folder, call):
    first = call("stage", offset=0)
    size = int(first["stage_size"])
    if not 0 < size < 80_000_000:
        raise ValueError("Unexpected size for the recorded USD stage")
    blocks = [base64.b64decode(first["data"], validate=True)]
    chunk = len(blocks[0])
    if not chunk:
        raise ValueError("The service returned an empty first chunk")

    def read(offset):
        msg = call("stage", offset=offset)
        if int(msg["offset"]) != offset or int(msg["stage_size"]) != size:
            raise ValueError("Stage changed during download")
        return base64.b64decode(msg["data"], validate=True)

    with ThreadPoolExecutor(max_workers=3) as pool:
        blocks.extend(pool.map(read, range(chunk, size, chunk)))
    stage = b"".join(blocks)
    if len(stage) != size or not stage.startswith(b"#usda"):
        raise ValueError("Incomplete USD recording")
    (folder / "flight.usda").write_bytes(stage)
    return hashlib.sha256(stage).hexdigest()


def collect(profile, folder, smoke, hz, target):
    if set(target) != set(TARGET_FIELDS) or not all(target.values()):
        raise ValueError("Supply all four target identifiers")
    call = partial(command, target)
    folder.mkdir(parents=True, exist_ok=True)
    submitted = datetime.now(timezone.utc).isoformat()
    key = call("run", profile=profile, smoke=smoke, dt_s=1 / hz)["run_key"]
    deadline = time.monotonic() + 1860
    while time.monotonic() < deadline:
        status = call("status")
        if status["run_key"] != key:
            raise RuntimeError("The service is now running another mission")
        if status["status"] == "complete":
            break
        if status["status"] == "failed":
            (folder / "engine-diagnostics.txt").write_text(call("diagnostics")["engine_output"])
            raise RuntimeError(status["error"])
        time.sleep(5)
    else:
        raise TimeoutError("The service has not reported completion yet")
    report = json.loads(call("result")["result_json"])
    if not smoke and any(report["profile"].get(k) != v for k, v in profile.items()):
        raise ValueError("The hosted result used a different profile")
    if abs(report["backend"]["physics_dt_s"] - 1 / hz) > 1e-9:
        raise ValueError("The hosted physics rate differs from the requested rate")
    (folder / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    stage_hash = collect_stage(folder, call) if report["backend"].get("measured_pose_animation") else None
    if call("status")["run_key"] != key:
        raise RuntimeError("A second flight started during collection")
    receipt = dict(target, run_key=key, profile=profile, smoke=smoke, hz=hz, stage_sha256=stage_hash,
                   submitted_utc=submitted, retrieved_utc=datetime.now(timezone.utc).isoformat())
    (folder / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(f"Saved {report['backend']['engine']} results to {folder}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--hz", type=int, choices=(20, 30, 60), default=60)
    for field in TARGET_FIELDS:
        parser.add_argument(f"--{field}", required=True, help=f"Explicit Viam {field} identifier")
    args = parser.parse_args()
    collect(json.loads(args.profile.read_text()), args.out, args.smoke, args.hz,
            {name: getattr(args, name) for name in TARGET_FIELDS})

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

TARGET = {
    "organization": "6d6c7293-bc67-43e4-9c8b-31c76aac27d3", "location": "npt87cjkka",
    "machine": "e3881122-15c8-43e7-89a6-e80ff09d7f26", "part": "c710a13a-21b3-4d16-893b-8413c478d79a",
}


def command(action, **kwargs):
    data = {"name": "native-flight", "command": {"command": action, **kwargs}}
    args = ["viam", "machines", "part", "run", *(f"--{k}={v}" for k, v in TARGET.items()),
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


def collect_stage(folder):
    first = command("stage", offset=0)
    size = int(first["stage_size"])
    if not 0 < size < 80_000_000:
        raise ValueError("Unexpected size for the recorded USD stage")
    blocks = [base64.b64decode(first["data"], validate=True)]
    chunk = len(blocks[0])
    if not chunk:
        raise ValueError("The service returned an empty first chunk")

    def read(offset):
        msg = command("stage", offset=offset)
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


def collect(profile, folder, smoke, hz):
    folder.mkdir(parents=True, exist_ok=True)
    submitted = datetime.now(timezone.utc).isoformat()
    key = command("run", profile=profile, smoke=smoke, dt_s=1 / hz)["run_key"]
    deadline = time.monotonic() + 960
    while time.monotonic() < deadline:
        status = command("status")
        if status["run_key"] != key:
            raise RuntimeError("The service is now running another mission")
        if status["status"] == "complete":
            break
        if status["status"] == "failed":
            (folder / "engine-diagnostics.txt").write_text(command("diagnostics")["engine_output"])
            raise RuntimeError(status["error"])
        time.sleep(5)
    else:
        raise TimeoutError("The service has not reported completion yet")
    report = json.loads(command("result")["result_json"])
    if not smoke and any(report["profile"].get(k) != v for k, v in profile.items()):
        raise ValueError("The hosted result used a different profile")
    if abs(report["backend"]["physics_dt_s"] - 1 / hz) > 1e-9:
        raise ValueError("The hosted physics rate differs from the requested rate")
    (folder / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    stage_hash = collect_stage(folder) if report["backend"].get("measured_pose_animation") else None
    if command("status")["run_key"] != key:
        raise RuntimeError("A second flight started during collection")
    receipt = dict(TARGET, run_key=key, profile=profile, smoke=smoke, hz=hz, stage_sha256=stage_hash,
                   submitted_utc=submitted, retrieved_utc=datetime.now(timezone.utc).isoformat())
    (folder / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(f"Saved {report['backend']['engine']} results to {folder}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--hz", type=int, choices=(20, 30, 60), default=60)
    args = parser.parse_args()
    collect(json.loads(args.profile.read_text()), args.out, args.smoke, args.hz)

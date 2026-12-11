"""Compare complete Viam trial reports and their captured images."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
from statistics import median
from urllib.parse import quote

from viam_trials import EXPECTED, check_week, matches_trial


def load_report(path, engine, lighting):
    file = path / "report.json" if path.is_dir() else path
    report = json.loads(file.read_text(encoding="utf-8"))
    if (report.get("source"), report.get("engine"), report.get("lighting"), report.get("complete")) != (
            "viam_live", engine, lighting, True):
        raise ValueError(f"{file}: expected a complete live {engine} {lighting} report")
    cases = ["go"] if lighting == "shadow" else list(EXPECTED)
    groups = {case: [] for case in cases}
    ids = set()
    for trial in report["trials"]:
        result = trial["result"]
        run_id = result["run_id"]
        case = trial["case"]
        if (not run_id or run_id in ids or case not in groups or result.get("infrastructure_error")
                or (result.get("backend"), result.get("lighting")) != (engine, lighting)):
            raise ValueError(f"{file}: invalid or duplicated live result")
        ids.add(run_id)
        expected_phases = {"home"} if case == "hold" else {"home", "site"}
        if set(trial["frames"]) != expected_phases:
            raise ValueError(f"{file}: missing frame for {run_id}")
        for phase, filename in trial["frames"].items():
            if Path(filename).name != filename:
                raise ValueError("Unexpected frame path")
            image = file.parent / filename
            if sha256(image.read_bytes()).hexdigest() != result["evidence"][phase + "_sha256"]:
                raise ValueError(f"{file}: frame does not match run {run_id}: {filename}")
        groups[case].append(trial)
    for case, group in groups.items():
        repeats = sorted(t["repeat"] for t in group)
        if len(group) < 3 or repeats != list(range(1, len(group) + 1)):
            raise ValueError(f"{file}: {case} needs at least three distinct consecutive repeats")
    return report, groups, file.parent


def values(group, get):
    return ", ".join(str(value) for value in sorted({get(t["result"]) for t in group}))


def read_week(report, folder):
    file = folder / "week.json"
    if "week_file" not in report:
        if file.exists():
            raise ValueError(f"{file}: unreferenced week receipt; check the baseline run")
        return None
    if report["week_file"] != "week.json" or not file.is_file():
        raise ValueError(f"{folder}: declared week receipt must be an available sibling week.json")
    receipt = json.loads(file.read_text(encoding="utf-8"))
    for key in ("source", "machine", "host", "module_version", "engine_version"):
        if not report.get(key) or receipt.get(key) != report[key]:
            raise ValueError(f"{file}: week receipt {key} differs from baseline")
    result = receipt["result"]
    checks = check_week(result, report["engine"])
    if receipt.get("checks") != checks or not all(checks.values()):
        raise ValueError(f"{file}: week receipt failed recomputed checks")
    return result


def week_table(reports):
    weeks = [read_week(report, folder) for report, _, folder in reports]
    lines = ["## Seven-day energy model", ""]
    missing = [report["engine"] for (report, _, _), week in zip(reports, weeks) if week is None]
    if missing:
        return lines + ["The baseline for " + " and ".join(missing) +
                        " has no seven-day receipt. A cross-engine energy comparison is pending.", ""]
    for key in ("sunless_checkpoints", "equal_mass_comparison"):
        if weeks[0][key] != weeks[1][key]:
            raise ValueError(f"Week inputs or outputs differ between hosts for {key}")
    lines += ["Recording hours under zero sunlight, from each host’s verified week receipt.", "",
              "| Scenario | MuJoCo (h) | Isaac (h) |", "|---|---:|---:|"]
    for wh in ("416", "400"):
        a, b = (w["sunless_checkpoints"][wh]["recording_hours"] for w in weeks)
        lines.append(f"| {wh} Wh at site | {a:g} | {b:g} |")
    for design, title in (("battery", "Battery only"), ("hybrid", "Hydrogen hybrid")):
        a, b = (w["equal_mass_comparison"][design]["week"]["recording_hours"] for w in weeks)
        lines.append(f"| {title}, 2 kg power system | {a:g} | {b:g} |")
    return lines + [""]


def camera_pair(reports, output):
    frames, captions = [], []
    for report, groups, folder in reports:
        runs = sorted(groups["go"], key=lambda item: item["repeat"])
        # Favor a credited sample. Keep a missed detection visible when every trial fails.
        selected = next((t for t in runs if t["result"]["passed"]), runs[0])
        result = selected["result"]
        path = quote(os.path.relpath(folder / selected["frames"]["site"], output.parent))
        name = report["engine"]
        frames.append(f"![{name} GO site camera]({path})")
        verdict = "PASS" if result["passed"] else "FAIL"
        captions.append(f"Repeat {selected['repeat']}, {verdict}, "
                        f"{result['metrics']['marker_pixels']:g} marker pixels")
    return ["| MuJoCo site camera | Isaac site camera |", "|---|---|",
            "| " + " | ".join(frames) + " |", "| " + " | ".join(captions) + " |", ""]


def comparison(args):
    lines = ["# Field drone simulator comparison", ""]
    baseline = None
    test_ok = True
    for lighting in ("default", "shadow"):
        inputs = (args.mujoco, args.isaac) if lighting == "default" else (args.mujoco_shadow, args.isaac_shadow)
        if not all(inputs):
            lines += ["Shadow trials have not been compared.", ""]
            continue
        reports = [load_report(path, engine, lighting) for path, engine in zip(inputs, ("mujoco", "isaac"))]
        if reports[0][0]["machine"] == reports[1][0]["machine"]:
            raise ValueError("The two simulator reports must identify separate machines")
        if reports[0][0]["module_version"] != reports[1][0]["module_version"]:
            raise ValueError("The two simulator reports must use the same mission module version")
        if lighting == "default":
            baseline = reports
        else:
            for (normal, _, _), (shadow, _, _) in zip(baseline, reports):
                for field in ("machine", "host", "engine_version", "module_version"):
                    if normal[field] != shadow[field]:
                        raise ValueError(f"{shadow['engine']} shadow report differs from baseline for {field}")
        lines += ["## " + ("Default lighting" if lighting == "default" else "Low-angle lighting"), ""]
        for report, _, _ in reports:
            lines.append(f"- {report['engine']} on {report['host']}, simulator {report['engine_version']}, "
                         f"module {report['module_version']}, started {report['started_utc']}.")
        lines += ["", *camera_pair(reports, args.output),
                  "Landing error is the largest measured distance from a target pad across repeats. "
                  "A GO trial includes the sampling and home pads. A HOLD trial measures the home pad.", "",
                  "| Case | Engine | Met test | Decision | Samples | Reserve (Wh) | Max pad error (cm) "
                  "| Median run (s) | Marker pixels | Captured frame |",
                  "|---|---|---:|---|---:|---:|---:|---:|---:|---|"]
        differences = []
        for case in reports[0][1]:
            signatures = []
            for report, groups, folder in reports:
                group = groups[case]
                successes = sum(matches_trial(case, lighting, t["result"]) for t in group)
                test_ok &= successes == len(group)
                read = lambda key: values(group, lambda result: result["metrics"][key])
                phase = "home" if case == "hold" else "site"
                relative = os.path.relpath(folder / group[0]["frames"][phase], args.output.parent)
                landing = 100 * max(max(t["result"]["metrics"]["home_error_m"],
                                        t["result"]["metrics"].get("site_error_m", 0)) for t in group)
                elapsed = median(t["result"]["metrics"]["elapsed_s"] for t in group)
                decisions = values(group, lambda result: result["decision"])
                lines.append(f"| {case} | {report['engine']} | {successes}/{len(group)} | {decisions} | {read('samples')} "
                             f"| {read('reserve_wh')} | {landing:.2f} | {elapsed:.2f} | {read('marker_pixels')} "
                             f"| [{phase}](<{relative}>) |")
                signatures.append({(t["result"]["decision"], t["result"]["metrics"]["samples"],
                                    t["result"]["metrics"]["reserve_wh"], t["result"]["passed"]) for t in group})
            if signatures[0] != signatures[1] or len(signatures[0]) != 1:
                differences.append(case)
        lines += ["", ("Observed outcomes differed across engines or repeats for " + ", ".join(differences) + "."
                      if differences else "Both engines repeated the same decisions, sample counts, reserves and verdicts."), ""]
    lines.extend(week_table(baseline))
    lines.append("Run times include camera and service I/O on the named hosts. The energy model uses illustrative costs.")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return test_ok


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for engine in ("mujoco", "isaac"):
        parser.add_argument("--" + engine, required=True, type=Path)
        parser.add_argument("--" + engine + "-shadow", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if bool(args.mujoco_shadow) != bool(args.isaac_shadow):
        parser.error("Provide both shadow reports to compare lighting")
    raise SystemExit(0 if comparison(args) else 1)

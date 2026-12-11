"""Measure simulated mission endurance for explicit sampling schedules at a 300 m post."""

import argparse
import hashlib
import importlib.util
import json
import math
import platform
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
if not __package__:  # Allow python tools/flight_endurance.py from any directory.
    sys.path.insert(0, str(ROOT))
from src.models import h2sim

OUT_DIR = ROOT / "output/endurance"
TIME_LIMIT_S = 1200.0
POST_M = 300.0


def study_grid():
    # Wind can change which segment of a seeded gust sequence the return encounters.
    # Keep every tested schedule rather than assuming a monotonic threshold.
    calm = {
        1: [1, 15, 30],
        3: [15, 180, 210, 230, 250, 260, 262, 263, 265, 270, 300],
        5: [15, 420, 450, 480, 510, 530, 535, 536, 540, 570, 600],
    }
    gusty = {
        1: [15, 30, 45, 50, 55, 56, 58, 60, 90, 120, 150, 180],
        2: [15, 18, 20, 22, 25, 26, 27, 28, 30, 45, 60, 90, 120, 150, 180],
    }
    return [(fuel, 0, 1, t) for fuel, dwells in calm.items() for t in dwells] + [
        (3, 8, seed, t) for seed, dwells in gusty.items() for t in dwells
    ]


def source_hashes(fuel_model):
    sources = [Path(h2sim.__file__), Path(h2sim.h2power.__file__)]
    if fuel_model == "corrected":
        sources.append(Path(__file__).with_name("endurance_fuel_cell.py"))
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}


def aircraft_mass_kg(sim):
    scene = sim.mujoco.MjModel.from_xml_string(sim.SCENE_XML)
    return float(scene.body_subtreemass[scene.body("drone").id])


def private_model(dwell_s, timeout_s, fuel_model="judge-baseline"):
    if not all(math.isfinite(t) and t > 0 for t in (dwell_s, timeout_s)):
        raise ValueError("Dwell and time limit must be finite and positive.")
    spec = importlib.util.spec_from_file_location("src.models._endurance_h2sim", h2sim.__file__)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if fuel_model == "corrected":
        if __package__:
            from .endurance_fuel_cell import install
        else:
            from endurance_fuel_cell import install
        install(module)
    elif fuel_model != "judge-baseline":
        raise ValueError(f"Unknown fuel model {fuel_model!r}")
    module.SAMPLE_HOLD_S = dwell_s
    module.TIMEOUT_S = timeout_s
    return module


def run_trial(case, fuel_model="judge-baseline", timeout_s=TIME_LIMIT_S):
    fuel, wind, seed, dwell = case
    sim = private_model(dwell, timeout_s, fuel_model)
    ground_id = None
    started_airborne = None
    climbed = False
    touchdown = None
    last_time = 0.0

    def observe(k, model, data):
        nonlocal ground_id, started_airborne, climbed, touchdown, last_time
        last_time = data.time
        if ground_id is None:
            ground_id = model.geom("ground").id
            started_airborne = not any(ground_id in (c.geom1, c.geom2) for c in data.contact)
        if data.qpos[2] > 1.0:
            climbed = True
        if climbed and touchdown is None and data.ncon:
            if any(ground_id in (c.geom1, c.geom2) for c in data.contact):
                touchdown = round(float(data.time), 2)

    result = sim.fly(fuel, wind, seed, post_x=POST_M, observer=observe, keep_trace=False)
    checks = {key: bool(ok) for key, ok in sim.score("GO", result, fuel).items()}
    return {
        "h2_start_g": fuel, "wind_m_s": wind, "gust_seed": seed, "requested_dwell_s": dwell,
        "within_limits": all(checks.values()), "checks": checks,
        "sampled": result["sampled"], "landed_on_pad": result["landed_on_pad"],
        "crashed": result["crashed"], "ground_clear_on_first_step": started_airborne,
        "first_ground_contact_after_climb_s": touchdown, "model_stop_s": round(float(last_time), 2),
        "h2_end_g": result["h2_end_g"], "h2_used_g": result["h2_used_g"],
        "h2_usable_end_g": result["h2_usable_end_g"],
        "tank_start_bar": result["tank_start_bar"], "tank_end_bar": result["tank_end_bar"],
        "sample_temp_c": result.get("sample_temp_c"), "sample_quality": result.get("sample_quality"),
        "h2_exhausted_at_s": result["h2_out_at_s"],
        "minimum_battery_soc": float(result["min_battery_soc"]),
        "final_xyz_m": result["final_xyz"],
    }


def forecast(case, fuel_model, timeout_s):
    fuel, wind, _, dwell = case
    model = private_model(dwell, timeout_s, fuel_model)
    # Match the judge's conservative wind/seed and fuel-rich planning rollout.
    predicted = model.fly(1000.0, wind * 1.3, seed=99, post_x=POST_M, keep_trace=False)
    cutoff_g = model.h2power.UNUSABLE_G
    required = float(predicted["h2_used_g"]) * 1.15 + model.H2_RESERVE_G + cutoff_g
    checks = model.score("GO", predicted, 1000.0)
    # The fuel-rich test estimates required fuel. The budget check uses the
    # requested tank, not the remaining fuel in that planning rollout.
    del checks["hydrogen_reserve_kept"]
    checks["available_fuel_covers_budget"] = fuel >= required
    checks = {name: bool(value) for name, value in checks.items()}
    reasons = [name for name, passed in checks.items() if not passed]
    return {
        "decision": "HOLD" if reasons else "GO", "failure_reasons": reasons, "checks": checks,
        "forecast_wind_m_s": wind * 1.3, "forecast_seed": 99, "requested_dwell_s": dwell,
        "available_h2_g": fuel, "forecast_consumption_g": predicted["h2_used_g"],
        "fuel_margin_fraction": 0.15, "reserve_g": model.H2_RESERVE_G,
        "regulator_cutoff_g": cutoff_g,
        "required_h2_g": round(required, 5), "forecast_time_limit_s": timeout_s,
        "forecast_model_stop_s": predicted["flight_time_s"],
        "forecast_final_xyz_m": predicted["final_xyz"],
        "forecast_final_pad_distance_m": round(math.hypot(*predicted["final_xyz"][:2]), 2),
        "forecast_minimum_battery_soc": float(predicted["min_battery_soc"]),
    }


def summarize(rows):
    by_scenario = {}
    for row in rows:
        key = (row["h2_start_g"], row["wind_m_s"], row["gust_seed"])
        by_scenario.setdefault(key, []).append(row)
    summary = []
    for (fuel, wind, seed), trials in by_scenario.items():
        ordered = sorted(trials, key=lambda row: row["requested_dwell_s"])
        good = [r for r in ordered if r["within_limits"]]
        longest = good[-1] if good else None
        nearby = next((r for r in ordered if not r["within_limits"] and
                       (longest is None or r["requested_dwell_s"] > longest["requested_dwell_s"])), None)
        summary.append({
            "h2_start_g": fuel, "wind_m_s": wind, "gust_seed": seed,
            "tested_dwell_seconds": [r["requested_dwell_s"] for r in ordered],
            "passing_dwell_seconds": [r["requested_dwell_s"] for r in good],
            "longest_passing_tested_dwell_s": longest["requested_dwell_s"] if longest else None,
            "touchdown_at_longest_passing_tested_dwell_s":
                longest["first_ground_contact_after_climb_s"] if longest else None,
            "next_tested_failing_dwell_s": nearby["requested_dwell_s"] if nearby else None,
        })
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--fuel-model", choices=["judge-baseline", "corrected"], default="corrected",
                        help="Both use the checkout's hydrogen model. 'corrected' also validates net-power requests.")
    parser.add_argument("--out", type=Path, help="write the results to a JSON file")
    one = parser.add_argument_group("single scheduled flight (otherwise run the study grid)")
    one.add_argument("--h2", type=float, help="starting hydrogen in grams, default 3")
    one.add_argument("--wind", type=float, help="mean tailwind out, in m/s, default 0")
    one.add_argument("--seed", type=int, help="nonnegative gust seed, default 1")
    one.add_argument("--dwell", type=float, help="continuous sampling seconds, default 15")
    one.add_argument("--preflight", action="store_true",
                     help="compare a conservative GO/HOLD forecast with one hypothetical forced flight")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be at least 1")
    single = args.preflight or any(value is not None for value in (args.h2, args.wind, args.seed, args.dwell))
    if single:
        fuel = 3.0 if args.h2 is None else args.h2
        wind = 0.0 if args.wind is None else args.wind
        seed = 1 if args.seed is None else args.seed
        dwell = 15.0 if args.dwell is None else args.dwell
        if not (0 <= fuel <= 50 and 0 <= wind <= 15 and seed >= 0 and 0 < dwell <= TIME_LIMIT_S):
            parser.error("Use 0–50 g hydrogen, 0–15 m/s wind, a nonnegative seed, and a positive dwell up to 1200 s.")
        cases = [(fuel, wind, seed, dwell)]
    else:
        cases = study_grid()
    hashes = source_hashes(args.fuel_model)
    comparison_limit = max(240.0, 240.0 + cases[0][3] - 15.0) if args.preflight else TIME_LIMIT_S
    preflight = forecast(cases[0], args.fuel_model, comparison_limit) if args.preflight else None
    if single:
        results = [run_trial(cases[0], args.fuel_model, comparison_limit)]
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            results = list(pool.map(partial(run_trial, fuel_model=args.fuel_model), cases))
    if hashes != source_hashes(args.fuel_model):
        raise RuntimeError("A model source changed while trials were running. Repeat the study.")
    sim = private_model(15.0, TIME_LIMIT_S, args.fuel_model)
    mass_kg = aircraft_mass_kg(sim)
    output = {
        "scope": "Offline MuJoCo scheduled mission test. Every flight is forced to depart, bypassing preflight GO/HOLD. No fuel-cell fault.",
        "fuel_model": args.fuel_model, "source_sha256": hashes,
        "mujoco_version": sim.mujoco.__version__, "numpy_version": sim.np.__version__,
        "python_version": platform.python_version(), "post_distance_m": POST_M,
        "aircraft_mass_kg": mass_kg,
        "sample_radius_m": sim.SAMPLE_RADIUS, "sample_height_m": sim.CRUISE_ALT,
        "fuel_reserve_g": sim.H2_RESERVE_G, "minimum_battery_soc_exclusive": 0.05,
        "time_limit_s": TIME_LIMIT_S, "physics_step_s": 0.01,
        "time_definition": "Seconds of simulated time from the launch command. The drone spawns clear of the ground. The touchdown observation is the first step reporting ground contact after climbing above 1 m. The model also reports its later stop time.",
        "sampling_definition": "The simulated temperature probe records during sampling. Completion requires an uninterrupted dwell within the site radius.",
        "pass_definition": "The native GO score requires a completed dwell, a landing on the pad, no crash, at least 0.30 g usable hydrogen above the regulator cutoff, and minimum battery SOC above 5%.",
        "interpretation": "Passing and failing tested schedules only. Gust timing changes with dwell; the longest passing tested dwell is not a universal maximum. 1 g and windy 3 g flights can depart here even if the live planner would HOLD.",
        "summary": summarize(results), "trials": results,
    }
    if single:
        r = results[0]
        flight = {
            "verdict": "PASS" if r["within_limits"] else "FAIL", "fuel_model": args.fuel_model,
            "aircraft_mass_kg": mass_kg, "post_distance_m": POST_M,
            "hydrogen_reserve_required_g": sim.H2_RESERVE_G, **r,
        }
        if preflight is not None:
            output.pop("trials")
            output.pop("summary")
            output.update(
                scope="Offline forecast and a separate hypothetical departure using the requested wind and seed.",
                interpretation="GO or HOLD is the forecast decision. PASS or FAIL describes what the separate forced flight did, even when the forecast advised HOLD.",
                time_limit_s=comparison_limit, forecast=preflight, hypothetical_realized_flight=flight,
            )
        print(json.dumps(output if preflight is not None else flight, indent=2, allow_nan=False))
        if args.out is None:
            return
    out = args.out or OUT_DIR / ("flight_endurance.json" if args.fuel_model == "corrected" else "judge_baseline.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", dir=out.parent, delete=False) as f:
        json.dump(output, f, indent=2, allow_nan=False)
        f.write("\n")
        temporary = Path(f.name)
    temporary.replace(out)
    print(f"{len(results)} trials written to {out}")
    for scenario in output.get("summary", []):
        print(json.dumps(scenario))


if __name__ == "__main__":
    main()

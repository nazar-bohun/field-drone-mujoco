"""Offline station-keeping experiment using the current HydroDrone flight model."""

import argparse
import json
import math
from pathlib import Path

if __package__:
    from .flight_endurance import aircraft_mass_kg, private_model, source_hashes
else:
    from flight_endurance import aircraft_mass_kg, private_model, source_hashes


def hover_trial(hydrogen_g, time_limit_s):
    if not math.isfinite(hydrogen_g) or hydrogen_g <= 0:
        raise ValueError("hydrogen must be a positive number of grams")
    # The native controller climbs to the normal sampling height directly above
    # the pad. Its dwell extends beyond the test, so it never commands a return.
    model = private_model(time_limit_s + 1, time_limit_s, "corrected")
    flight = model.fly(hydrogen_g, 0, seed=1, post_x=0)
    trace = flight["trace"]

    def first_observed(predicate):
        return next((row["t"] for row in trace if predicate(row)), None)

    return {
        "aircraft_mass_kg": aircraft_mass_kg(model), "initial_hydrogen_g": hydrogen_g,
        "start_battery_wh": 0.9 * model.BATT_WH, "target_height_m": model.CRUISE_ALT,
        "wind_m_s": 0, "source_sha256": source_hashes("corrected"), "fuel_model": "corrected",
        "time_origin": "launch command", "trace_interval_s": 0.2, "time_limit_s": time_limit_s,
        "first_observed_at_or_below_h2_reserve_s": first_observed(
            lambda r: r["h2_g"] <= model.H2_RESERVE_G + model.h2power.UNUSABLE_G),
        "hydrogen_depleted_s": flight["h2_out_at_s"],
        "first_observed_at_or_below_five_percent_battery_s": first_observed(lambda r: r["soc"] <= 0.05),
        "stop_s": flight["flight_time_s"], "crashed": flight["crashed"],
        "end_reason": "simulated ground impact" if flight["crashed"] else "time limit",
        "trace": trace,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--h2", type=float, default=3.0, help="total hydrogen loaded in grams")
    parser.add_argument("--time-limit", type=float, default=1200.0, help="simulated seconds")
    parser.add_argument("--out", type=Path, help="save full trace and event times")
    args = parser.parse_args()
    result = hover_trial(args.h2, args.time_limit)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "trace"}, indent=2))

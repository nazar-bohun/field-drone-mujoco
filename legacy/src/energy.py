"""Illustrative electrical budgets for an environmental monitoring mission.

All stored energies are usable electrical Wh at the DC bus. Solar inputs are
hourly mean net W at that same bus. The buffer has ideal charge efficiency.
Fuel-cell energy cannot be refilled in the field. All powers are continuous
limits; compare against a measured system before making an endurance claim.
"""
from dataclasses import asdict, dataclass, replace
import math

HOURS = 168
EPS = 1e-8


def nonnegative(**values):
    for label, value in values.items():
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{label} must be finite and nonnegative")


@dataclass(frozen=True)
class Store:
    battery_wh: float
    cell_wh: float
    capacity_wh: float
    battery_max_w: float
    cell_max_w: float
    charge_max_w: float

    def __post_init__(self):
        nonnegative(**asdict(self))
        if self.battery_wh > self.capacity_wh + EPS:
            raise ValueError("battery exceeds usable capacity")

    @property
    def available_wh(self):
        return self.battery_wh + self.cell_wh

    def supply(self, load_w, hours=1.0, solar_w=0.0):
        """Return the new store or None if the whole interval cannot be served.

        Constant hourly solar serves the load directly, then charges the buffer.
        The stack covers residual load first, preserving battery peak power.
        Excess solar is curtailed. The stack does not charge the buffer.
        """
        nonnegative(load_w=load_w, hours=hours, solar_w=solar_w)
        deficit_wh = max(0.0, load_w - solar_w) * hours
        cell_used = min(deficit_wh, self.cell_wh, self.cell_max_w * hours)
        battery_used = deficit_wh - cell_used
        if battery_used > min(self.battery_wh, self.battery_max_w * hours) + EPS:
            return None
        charge = min(max(0.0, solar_w - load_w) * hours,
                     self.charge_max_w * hours, self.capacity_wh - self.battery_wh)
        return replace(self, battery_wh=max(0.0, self.battery_wh - battery_used + charge),
                       cell_wh=max(0.0, self.cell_wh - cell_used))


def run_week(at_site, solar_profile=None, recorder_w=2.0, return_w=120.0,
             return_hours=0.5, reserve_wh=20.0):
    """From arrival, record consecutive whole hours while a dark return remains feasible.

    Return immediately before the next hour would compromise return thrust power
    or leave less than the stipulated post-return electrical energy reserve.
    A failed initial return is reported separately from zero observation hours.
    """
    nonnegative(recorder_w=recorder_w, return_w=return_w,
                return_hours=return_hours, reserve_wh=reserve_wh)
    sun = [0.0] * HOURS if solar_profile is None else list(solar_profile)
    if len(sun) != HOURS:
        raise ValueError("solar_profile must contain 168 hourly mean powers in watts")
    for watts in sun:
        nonnegative(solar_w=watts)
    store = at_site
    recorded = 0
    reason = "week_complete"
    for solar_w in sun:
        candidate = store.supply(recorder_w, solar_w=solar_w)
        if candidate is None:
            reason = "recorder_power_or_energy"
            break
        return_test = candidate.supply(return_w, hours=return_hours)
        if return_test is None or return_test.available_wh + EPS < reserve_wh:
            reason = "protect_return"
            break
        store = candidate
        recorded += 1
    home = store.supply(return_w, hours=return_hours)
    return_ok = home is not None and home.available_wh + EPS >= reserve_wh
    return {
        "recording_hours": recorded, "missed_hours": HOURS - recorded,
        "recorder_wh": recorder_w * recorded,
        "reason": reason, "returned_with_reserve": return_ok,
        "depart_site_battery_wh": store.battery_wh, "depart_site_cell_wh": store.cell_wh,
        "final_battery_wh": None if home is None else home.battery_wh,
        "final_cell_wh": None if home is None else home.cell_wh,
        "final_wh": None if home is None else home.available_wh,
    }


def week_checkpoints():
    """Zero-sun 416/400 usable Wh cases, initialized at the field site."""
    return {str(wh): run_week(Store(wh, 0.0, wh, 200.0, 0.0, 0.0))
            for wh in (416, 400)}


def compare_equal_mass(solar_profile=None):
    """Compare two example power systems sharing the same airframe and mission.

    These are illustrative mass, power and energy assumptions. Both systems
    start full before consuming the same 60 Wh outbound with zero solar.
    The 2 kg power budget excludes common payload, airframe and solar hardware.
    """
    sun = None if solar_profile is None else list(solar_profile)
    # Hydrogen kg and tank kg are separate; the storage vessel mass is empty.
    masses = {
        "battery": {"battery_kg": 2.0, "stack_kg": 0.0, "tank_kg": 0.0,
                    "aux_kg": 0.0, "hydrogen_kg": 0.0},
        "hybrid": {"battery_kg": 0.4, "stack_kg": 0.4, "tank_kg": 1.0,
                   "aux_kg": 0.174, "hydrogen_kg": 0.026},
    }
    pack_wh_kg = 230.0
    battery_w_kg = 400.0
    charge_w_kg = 100.0
    hydrogen_lhv_wh_kg = 33330.0
    stack_net_efficiency = 0.50
    results = {}
    for name, parts in masses.items():
        if not math.isclose(sum(parts.values()), 2.0):
            raise ValueError("the power-system masses must match the 2 kg budget")
        pack_kg = parts["battery_kg"]
        capacity = pack_kg * pack_wh_kg
        cell_wh = parts["hydrogen_kg"] * hydrogen_lhv_wh_kg * stack_net_efficiency
        start = Store(capacity, cell_wh, capacity, pack_kg * battery_w_kg,
                      50.0 if name == "hybrid" else 0.0, charge_w_kg * pack_kg)
        arrival = start.supply(120.0, hours=0.5)
        if arrival is None:
            raise ValueError(f"{name} cannot supply the outbound leg")
        results[name] = {
            "masses": parts, "total_power_system_kg": sum(parts.values()),
            "initial_store": asdict(start), "at_site_wh": arrival.available_wh,
            "week": run_week(arrival, sun),
        }
    results["assumptions"] = {
        "usable_pack_wh_per_kg": pack_wh_kg, "battery_output_w_per_kg": battery_w_kg,
        "charge_w_per_kg": charge_w_kg, "hydrogen_lhv_wh_per_kg": hydrogen_lhv_wh_kg,
        "net_stack_efficiency": stack_net_efficiency, "outbound_and_return_w": 120.0,
        "hours_per_leg": 0.5, "recorder_w": 2.0, "required_post_return_wh": 20.0,
        "common_mass": "Same airframe, payload and solar hardware excluded from both budgets.",
        "interpretation": "Illustrative inputs and net electrical energy only.",
    }
    results["extra_observation_hours"] = (
        results["hybrid"]["week"]["recording_hours"] - results["battery"]["week"]["recording_hours"]
    )
    return results


if __name__ == "__main__":
    import json
    print(json.dumps({"sunless_checkpoints": week_checkpoints(),
                      "equal_mass_comparison": compare_equal_mass()}, indent=2))

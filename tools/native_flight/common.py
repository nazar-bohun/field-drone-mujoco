"""Shared calm vertical mission, DC energy ledger and rotor loads. No simulator dependency."""
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

GRAVITY = 9.81
AIR_DENSITY = 1.225
H2_LHV_WH_G = 33.33
HEIGHT_M = 6.0
DESCENT_SPEED_M_S = 0.7


@dataclass(frozen=True)
class Profile:
    name: str
    dry_mass_kg: float
    full_h2_g: float
    h2_reserve_g: float
    rotor_radius_m: float
    rotor_thrust_limit_n: float
    stack_net_w: float
    net_efficiency: float
    battery_wh: float
    battery_start_soc: float
    battery_min_soc: float
    battery_discharge_limit_w: float
    battery_charge_limit_w: float
    inaccessible_h2_g: float = 0.0
    figure_of_merit: float = 0.60
    drive_efficiency: float = 0.80
    avionics_w: float = 20.0
    stack_ramp_w_s: float = 150.0
    arm_offset_m: float = 0.18
    body_half_width_m: float = 0.12
    body_half_height_m: float = 0.08
    battery_charge_efficiency: float = 1.0
    battery_discharge_efficiency: float = 1.0
    time_limit_s: float = 14400.0
    mission_distance_m: float = 0.0
    # (grams-force, motor + ESC electrical input W) for one isolated rotor.
    # When present, drive_efficiency is the supply converter efficiency only.
    rotor_static_gf_w: tuple = ()

    def __post_init__(self):
        values = asdict(self)
        del values["name"]
        del values["rotor_static_gf_w"]
        curve = tuple(tuple(row) for row in self.rotor_static_gf_w)
        if curve:
            if len(curve) < 2 or any(len(row) != 2 or not all(math.isfinite(x) and x > 0 for x in row) for row in curve):
                raise ValueError("Rotor bench curve requires at least two positive finite (gf, W) pairs")
            if any(t1 >= t2 or w1 >= w2 for (t1, w1), (t2, w2) in zip(curve, curve[1:])):
                raise ValueError("Rotor bench thrust and power must both increase")
        object.__setattr__(self, "rotor_static_gf_w", curve)
        if not self.name or not all(math.isfinite(v) and v >= 0 for v in values.values()):
            raise ValueError("A named profile with finite, nonnegative physical quantities is required")
        positive = (self.dry_mass_kg, self.rotor_radius_m, self.rotor_thrust_limit_n, self.battery_wh,
                    self.arm_offset_m, self.body_half_width_m, self.body_half_height_m, self.time_limit_s)
        efficiencies = (self.figure_of_merit, self.drive_efficiency, self.net_efficiency,
                        self.battery_charge_efficiency, self.battery_discharge_efficiency)
        if min(positive) <= 0 or not all(0 < e <= 1 for e in efficiencies):
            raise ValueError("Mass, dimensions, battery capacity, time limit and efficiencies must be positive; efficiencies must be ≤1")
        if self.rotor_radius_m > self.arm_offset_m:
            raise ValueError("Adjacent rotor disks overlap; increase arm_offset_m")
        if not 0 <= self.battery_min_soc < self.battery_start_soc <= 1:
            raise ValueError("Battery reserve must be below initial SOC and both must be in [0,1]")
        if self.inaccessible_h2_g + self.h2_reserve_g > self.full_h2_g:
            raise ValueError("Tank cutoff plus mission reserve exceeds the loaded gas")
        if self.stack_net_w > 0 and self.stack_ramp_w_s == 0:
            raise ValueError("A powered stack requires a positive ramp rate")

    @property
    def takeoff_mass_kg(self):
        return self.dry_mass_kg + self.full_h2_g / 1000

    @classmethod
    def load(cls, path):
        return cls(**json.loads(Path(path).read_text()))


@dataclass(frozen=True)
class State:
    """Body-center height relative to its resting height; native ground contact."""
    z_m: float
    vz_m_s: float
    contact: bool
    x_m: float = 0.0
    y_m: float = 0.0
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    orientation_wxyz: tuple | None = None
    angular_velocity_body_rad_s: tuple | None = None


@dataclass(frozen=True)
class Command:
    rotor_forces_n: tuple
    mass_kg: float


def static_motor_input_w(curve, thrust_gf):
    """Interpolate static electrical measurements. Outside the stand range use anchored T^1.5."""
    if thrust_gf <= 0:
        return 0.0
    if thrust_gf < curve[0][0] or thrust_gf > curve[-1][0]:
        thrust, watts = curve[0] if thrust_gf < curve[0][0] else curve[-1]
        return watts * (thrust_gf / thrust) ** 1.5
    for (low, low_w), (high, high_w) in zip(curve, curve[1:]):
        if thrust_gf <= high:
            return low_w + (high_w - low_w) * (thrust_gf - low) / (high - low)


def rotor_source_w(profile, thrust_n, climb_velocity):
    """Input at the source bus per rotor; axial-flow corrections are modeled."""
    if thrust_n <= 0:
        return 0.0
    area = math.pi * profile.rotor_radius_m**2
    half_v = 0.5 * climb_velocity
    hover_v_sq = thrust_n / (2 * AIR_DENSITY * area)
    disk_v = half_v + math.sqrt(half_v**2 + hover_v_sq)
    if profile.rotor_static_gf_w:
        static_w = static_motor_input_w(profile.rotor_static_gf_w, thrust_n / 0.00980665)
        return static_w * disk_v / math.sqrt(hover_v_sq) / profile.drive_efficiency
    return thrust_n * disk_v / (profile.figure_of_merit * profile.drive_efficiency)


def bus_power(profile, thrust_per_rotor_n, climb_velocity=0.0):
    return profile.avionics_w + 4 * rotor_source_w(profile, thrust_per_rotor_n, climb_velocity)


class Flight:
    """Call command(state), advance native physics by dt_s, then observe(new_state)."""
    def __init__(self, profile, dt_s=1/60):
        if not math.isfinite(dt_s) or not 0 < dt_s <= 0.10:
            raise ValueError("Use a positive physics step at most 0.10 seconds")
        self.profile, self.dt = profile, dt_s
        self.fuel = profile.full_h2_g
        self.battery = profile.battery_wh * profile.battery_start_soc
        self.minimum_soc = profile.battery_start_soc
        self.stack_w = self.t = self.hover_band_s = self.peak_bus_w = self.max_alt = 0.0
        self.hover_bus_ws = self.hover_stack_ws = 0.0
        self.energy = dict(bus=0., stack=0., battery_discharged=0., battery_charged=0., spilled=0.)
        self.steps = 0
        self.liftoff = self.on_station = self.descent = self.touchdown = None
        self.landing_speed = self.end_reason = self.descent_reason = None
        self.last = State(0., 0., True)
        self.before = self.last
        self.trace = []
        self.last_powers = (0., 0., 0.)

    @property
    def done(self):
        return self.end_reason is not None

    def _landing_trigger(self, state, mass):
        # Time to descend at the commanded speed plus terminal deceleration and contact.
        landing_s = max(0., state.z_m) / DESCENT_SPEED_M_S + 7.
        p = self.profile
        hover = bus_power(p, mass * GRAVITY / 4)
        refuel_margin = self.fuel - p.inaccessible_h2_g - p.h2_reserve_g
        if p.stack_net_w > 0 and p.full_h2_g > p.inaccessible_h2_g:
            max_landing_use_g = p.stack_net_w * landing_s / (3600 * H2_LHV_WH_G * p.net_efficiency)
            if refuel_margin <= max_landing_use_g:
                return "hydrogen reserve"
        stack_credit = min(self.stack_w, p.stack_net_w) if self.fuel > p.inaccessible_h2_g else 0.
        # A temporary cold-start ramp can also use the buffer. The same check
        # protects an underpowered stack whose battery drains throughout hover.
        battery_need_wh = max(0., 1.05 * hover - stack_credit) * landing_s / (3600 * p.battery_discharge_efficiency)
        if self.battery - p.battery_wh * p.battery_min_soc <= battery_need_wh:
            return "battery reserve"
        return None

    def command(self, state):
        p, dt = self.profile, self.dt
        self.before = state
        mass = p.dry_mass_kg + self.fuel / 1000
        if self.descent is None:
            reason = self._landing_trigger(state, mass)
            if reason:
                self.descent, self.descent_reason = self.t, reason
        target_height = HEIGHT_M if self.descent is None else -0.06
        target_v = max(-DESCENT_SPEED_M_S, min(1., 1.3 * (target_height - state.z_m)))
        accel = max(-2., min(2., 2.5 * (target_v - state.vz_m_s)))
        thrust = min(p.rotor_thrust_limit_n, mass * (GRAVITY + accel) / 4)
        desired_w = bus_power(p, thrust, state.vz_m_s)
        available = self._available_bus_power(desired_w)
        if desired_w > available:
            lo, hi = 0., thrust
            for _ in range(22):
                mid = (lo + hi) / 2
                if bus_power(p, mid, state.vz_m_s) > available:
                    hi = mid
                else:
                    lo = mid
            thrust = lo
        self._account_bus(min(available, bus_power(p, thrust, state.vz_m_s)))
        return Command((thrust,)*4, mass)

    def _available_bus_power(self, desired_w):
        p, dt = self.profile, self.dt
        charge_target = min(p.battery_charge_limit_w, max(0., p.battery_start_soc * p.battery_wh - self.battery) *
                            3600 / (p.battery_charge_efficiency * dt))
        target_w = min(p.stack_net_w, desired_w + charge_target)
        self.stack_w += max(-p.stack_ramp_w_s * dt, min(p.stack_ramp_w_s * dt, target_w - self.stack_w))
        usable_g = max(0., self.fuel - p.inaccessible_h2_g)
        self.stack_w = min(self.stack_w, usable_g * H2_LHV_WH_G * p.net_efficiency * 3600 / dt)
        self.fuel = max(p.inaccessible_h2_g, self.fuel - self.stack_w * dt / (3600 * H2_LHV_WH_G * p.net_efficiency))
        return self.stack_w + min(p.battery_discharge_limit_w, self.battery * p.battery_discharge_efficiency * 3600 / dt)

    def _account_bus(self, demand):
        p, dt = self.profile, self.dt
        discharge = max(0., demand - self.stack_w)
        charge = min(p.battery_charge_limit_w, max(0., self.stack_w - demand),
                     (p.battery_wh - self.battery) * 3600 / (p.battery_charge_efficiency * dt))
        self.battery = max(0., min(p.battery_wh, self.battery + (charge * p.battery_charge_efficiency -
                           discharge / p.battery_discharge_efficiency) * dt / 3600))
        self.minimum_soc = min(self.minimum_soc, self.battery / p.battery_wh)
        spill = max(0., self.stack_w - demand - charge)
        for k, w in zip(self.energy, (demand, self.stack_w, discharge, charge, spill)):
            self.energy[k] += w * dt / 3600
        self.last_powers = demand, self.stack_w, discharge - charge
        self.peak_bus_w = max(self.peak_bus_w, demand)

    def observe(self, state):
        self.steps += 1
        self.t = self.steps * self.dt
        self.last = state
        self.max_alt = max(self.max_alt, state.z_m)
        if self.liftoff is None and not state.contact and state.z_m > .005:
            self.liftoff = self.t
        if abs(state.z_m - HEIGHT_M) <= .10 and abs(state.vz_m_s) <= .15:
            if self.on_station is None:
                self.on_station = self.t
            self.hover_band_s += self.dt
            self.hover_bus_ws += self.last_powers[0] * self.dt
            self.hover_stack_ws += self.last_powers[1] * self.dt
        if self.liftoff is not None and state.contact:
            self.touchdown = self.t
            self.landing_speed = self.before.vz_m_s
            self.end_reason = "landed" if self.descent is not None and abs(self.landing_speed) < 1.0 else "unexpected ground contact"
        elif self.liftoff is None and self.t >= 10:
            self.end_reason = "failed to take off"
        elif self.t >= self.profile.time_limit_s:
            self.end_reason = "time limit"
        if self.steps == 1 or int(self.t / 30) > int((self.steps - 1) * self.dt / 30) or self.done:
            self.trace.append(dict(t_s=self.t, z_m=state.z_m, vz_m_s=state.vz_m_s, contact=bool(state.contact),
                                   h2_g=self.fuel, battery_soc=self.battery/self.profile.battery_wh,
                                   bus_w=self.last_powers[0], stack_w=self.last_powers[1], battery_w=self.last_powers[2]))

    def report(self):
        p = self.profile
        parameters = asdict(p)
        if not p.rotor_static_gf_w:
            del parameters["rotor_static_gf_w"]  # Historical profiles compare across recorded engine runs.
        h2_ok = self.fuel + 1e-8 >= p.inaccessible_h2_g + p.h2_reserve_g
        soc_ok = self.minimum_soc + 1e-9 >= p.battery_min_soc
        pad_error = math.hypot(self.last.x_m, self.last.y_m)
        return {
            "profile": parameters, "dt_s": self.dt, "wind_m_s": 0, "target_height_m": HEIGHT_M,
            "takeoff_mass_kg": p.takeoff_mass_kg, "final_mass_kg": p.dry_mass_kg + self.fuel / 1000,
            "end_reason": self.end_reason, "landing_trigger": self.descent_reason, "time_s": self.t,
            "liftoff_s": self.liftoff, "on_station_s": self.on_station, "start_descent_s": self.descent,
            "touchdown_s": self.touchdown,
            "airborne_s": None if self.touchdown is None or self.liftoff is None else self.touchdown - self.liftoff,
            "measured_hover_band_s": self.hover_band_s, "maximum_altitude_m": self.max_alt,
            "mean_hover_bus_w": self.hover_bus_ws / self.hover_band_s if self.hover_band_s else None,
            "mean_hover_stack_w": self.hover_stack_ws / self.hover_band_s if self.hover_band_s else None,
            "landing_vertical_velocity_m_s": self.landing_speed, "horizontal_pad_error_m": pad_error,
            "usable_start_h2_g": p.full_h2_g - p.inaccessible_h2_g, "tank_remaining_g": self.fuel,
            "h2_used_g": p.full_h2_g - self.fuel, "minimum_battery_soc": self.minimum_soc,
            "final_battery_soc": self.battery / p.battery_wh, "peak_bus_w": self.peak_bus_w,
            "energy_wh": self.energy, "reserve_met": h2_ok and soc_ok,
            "completed": self.end_reason == "landed" and self.on_station is not None and
                         pad_error <= .6 and h2_ok and soc_ok,
            "trace": self.trace,
        }


def run_backend(profile, backend, dt_s=1/60):
    if profile.mission_distance_m > 0:
        if __package__:
            from .sampling_flight import run_sampling
        else:
            from sampling_flight import run_sampling
        return run_sampling(profile, backend, dt_s)
    flight = Flight(profile, dt_s)
    state = backend.state()
    while not flight.done:
        command = flight.command(state)
        backend.step(command.rotor_forces_n, command.mass_kg)
        state = backend.state()
        flight.observe(state)
    return flight.report()

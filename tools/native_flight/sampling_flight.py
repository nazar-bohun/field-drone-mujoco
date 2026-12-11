"""Calm-air environmental station visit, driven by body-frame rotor forces."""
import math

if __package__:
    from .common import AIR_DENSITY, DESCENT_SPEED_M_S, GRAVITY, H2_LHV_WH_G, HEIGHT_M, Flight, bus_power, rotor_source_w
else:
    from common import AIR_DENSITY, DESCENT_SPEED_M_S, GRAVITY, H2_LHV_WH_G, HEIGHT_M, Flight, bus_power, rotor_source_w

CRUISE_M_S = 5.
DRAG_AREA_M2 = .10
SAMPLE_S = 15.


def clip(value, limit):
    return max(-limit, min(limit, value))


def rotor_demand(p, forces, vertical_speed, parasite_w):
    # Axial momentum approximation for vertical motion. Charge the horizontal
    # parasite work separately. Rotor inflow in forward flight is uncalibrated.
    rotor_w = sum(rotor_source_w(p, f, vertical_speed) for f in forces)
    return p.avionics_w + rotor_w + parasite_w / p.drive_efficiency


class SamplingFlight(Flight):
    def __init__(self, profile, dt_s):
        super().__init__(profile, dt_s)
        self.phase = "climb"
        self.events = [{"phase": "climb", "t_s": 0.}]
        self.station_s = self.continuous_s = self.max_x = self.max_speed = 0.
        self.sample_s = self.sample_pose = self.return_reason = None
        self.return_margins = None
        self.max_rotor_spread = self.max_tilt = 0.
        self.peak_rotor = 0.
        self.rotor_steps_outside_bench = 0

    def change(self, phase, s):
        self.phase = phase
        self.events.append(dict(phase=phase, t_s=self.t, x_m=s.x_m, y_m=s.y_m, z_m=s.z_m,
                                tank_g=self.fuel, battery_soc=self.battery / self.profile.battery_wh))

    def return_budget(self, s, mass):
        p = self.profile
        distance = math.hypot(s.x_m, s.y_m)
        # Travel plus braking/settling; upper-bound hydrogen draw at stack rating.
        transit_s = 1.15 * distance / CRUISE_M_S + 12.
        landing_s = max(0., s.z_m) / DESCENT_SPEED_M_S + 7.
        hover_w = bus_power(p, mass * GRAVITY / 4)
        travel_w = hover_w * 1.10 + .5 * AIR_DENSITY * DRAG_AREA_M2 * CRUISE_M_S**3 / p.drive_efficiency
        stack = p.stack_net_w if self.fuel > p.inaccessible_h2_g else 0.
        gas_need = stack * (transit_s + landing_s) / (3600 * H2_LHV_WH_G * p.net_efficiency)
        battery_need = (max(0., travel_w - stack) * transit_s +
                        max(0., 1.05 * hover_w - stack) * landing_s) / (3600 * p.battery_discharge_efficiency)
        if stack and self.fuel - p.inaccessible_h2_g - p.h2_reserve_g <= gas_need:
            reason = "hydrogen reserve"
        elif self.battery - p.battery_wh * p.battery_min_soc <= battery_need:
            reason = "battery reserve"
        else:
            return None
        return {"reason": reason, "return_distance_m": distance, "transit_budget_s": transit_s,
                "descent_budget_s": landing_s, "fuel_budget_g": gas_need, "battery_budget_wh": battery_need}

    def guidance(self, s, mass):
        distance = self.profile.mission_distance_m
        horizontal_speed = math.hypot(s.vx_m_s, s.vy_m_s)
        if self.phase == "climb" and abs(s.z_m - HEIGHT_M) < .15 and abs(s.vz_m_s) < .25:
            self.change("outbound", s)
        if self.phase == "outbound" and math.hypot(distance - s.x_m, s.y_m) < .75 and horizontal_speed < .5:
            self.change("on site", s)
        if self.phase not in ("return", "descend"):
            budget = self.return_budget(s, mass)
            if budget:
                self.return_margins = budget
                self.return_reason = budget["reason"]
                self.change("return", s)
        if self.phase == "return" and math.hypot(s.x_m, s.y_m) <= .30 and horizontal_speed < .22:
            self.descent, self.descent_reason = self.t, self.return_reason
            self.change("descend", s)
        return distance if self.phase in ("outbound", "on site") else 0.

    def forces(self, s, mass, target_x, drag):
        if s.orientation_wxyz is None or s.angular_velocity_body_rad_s is None:
            raise ValueError("Sampling flight requires measured attitude and body angular velocity")
        w, x, y, z = s.orientation_wxyz
        roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
        pitch = math.asin(clip(2*(w*y-z*x), 1.))
        heading = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        up_z = 1 - 2*(x*x+y*y)
        self.max_tilt = max(self.max_tilt, math.degrees(math.acos(clip(up_z, 1.))))
        aim_z = -.06 if self.phase == "descend" else HEIGHT_M
        vz_ref = max(-DESCENT_SPEED_M_S, min(1., 1.3*(aim_z-s.z_m)))
        az = clip(2.5*(vz_ref-s.vz_m_s), 2.)
        vx_ref, vy_ref = clip(.6*(target_x-s.x_m), CRUISE_M_S), clip(-.6*s.y_m, CRUISE_M_S)
        ax = clip(1.5*(vx_ref-s.vx_m_s)-drag[0]/mass, 2.4)
        ay = clip(1.5*(vy_ref-s.vy_m_s)-drag[1]/mass, 2.4)
        c, sn = math.cos(heading), math.sin(heading)
        pitch_ref = math.atan2(c*ax+sn*ay, GRAVITY+az)
        roll_ref = math.atan2(sn*ax-c*ay, GRAVITY+az)
        p = self.profile
        inertia = mass * (p.body_half_width_m**2 + p.body_half_height_m**2) / 3
        wx, wy, _ = s.angular_velocity_body_rad_s
        rx = inertia * (32*(roll_ref-roll)-9*wx) / (4*p.arm_offset_m)
        ry = inertia * (32*(pitch_ref-pitch)-9*wy) / (4*p.arm_offset_m)
        f = mass * (GRAVITY+az) / (4*max(.55, up_z))
        return tuple(max(0., min(p.rotor_thrust_limit_n, value)) for value in
                     (f+rx-ry, f+rx+ry, f-rx+ry, f-rx-ry))

    def act(self, s):
        p = self.profile
        self.before = s
        mass = p.dry_mass_kg + self.fuel/1000
        target = self.guidance(s, mass)
        speed = math.hypot(s.vx_m_s, s.vy_m_s)
        resistance = -.5*AIR_DENSITY*DRAG_AREA_M2*speed
        drag = (resistance*s.vx_m_s, resistance*s.vy_m_s, 0.)
        parasite_w = -resistance*speed**2
        forces = self.forces(s, mass, target, drag)
        demand = rotor_demand(p, forces, s.vz_m_s, parasite_w)
        available = self._available_bus_power(demand)
        if demand > available:
            lo, hi = 0., 1.
            for _ in range(22):
                scale = (lo+hi)/2
                if rotor_demand(p, [scale*f for f in forces], s.vz_m_s, parasite_w) > available:
                    hi = scale
                else:
                    lo = scale
            forces = tuple(lo*f for f in forces)
            demand = min(available, rotor_demand(p, forces, s.vz_m_s, parasite_w))
        self._account_bus(demand)
        self.max_rotor_spread = max(self.max_rotor_spread, max(forces)-min(forces))
        self.peak_rotor = max(self.peak_rotor, *forces)
        if p.rotor_static_gf_w:
            low_n = p.rotor_static_gf_w[0][0] * .00980665
            high_n = p.rotor_static_gf_w[-1][0] * .00980665
            self.rotor_steps_outside_bench += sum(force < low_n or force > high_n for force in forces)
        return forces, mass, drag

    def observe(self, s):
        super().observe(s)
        speed = math.hypot(s.vx_m_s, s.vy_m_s)
        self.max_x = max(self.max_x, s.x_m)
        self.max_speed = max(self.max_speed, speed)
        close = math.dist((s.x_m, s.y_m, s.z_m), (self.profile.mission_distance_m, 0., HEIGHT_M)) <= 1.
        if self.phase == "on site" and close and math.hypot(speed, s.vz_m_s) <= .5:
            self.station_s += self.dt
            self.continuous_s += self.dt
            if self.sample_s is None and self.continuous_s + 1e-9 >= SAMPLE_S:
                self.sample_s, self.sample_pose = self.t, (s.x_m, s.y_m, s.z_m)
        else:
            self.continuous_s = 0.
        if self.trace and self.trace[-1]["t_s"] == self.t:
            self.trace[-1].update(x_m=s.x_m, y_m=s.y_m, horizontal_speed_m_s=speed, phase=self.phase)

    def report(self):
        r = super().report()
        r.update(mission="calm environmental sampling and return", sample_observed_s=self.sample_s,
                 sample_xyz_m=self.sample_pose, observed_on_site_s=self.station_s, site_distance_m=self.profile.mission_distance_m,
                 phase_events=self.events, return_budget=self.return_margins, max_x_m=self.max_x,
                 peak_horizontal_speed_m_s=self.max_speed, peak_tilt_deg=self.max_tilt, peak_rotor_thrust_n=self.peak_rotor,
                 peak_rotor_thrust_spread_n=self.max_rotor_spread,
                 sampling_definition="15 consecutive simulated seconds within 1 m of the site center at 6 m and at ≤0.5 m/s. No sensor payload reading is modeled.",
                 aerodynamic_assumptions={"calm_horizontal_CdA_m2": DRAG_AREA_M2, "cruise_target_m_s": CRUISE_M_S})
        r["completed"] = r["completed"] and self.sample_s is not None
        if self.profile.rotor_static_gf_w and self.steps:
            r["rotor_step_fraction_outside_static_bench"] = self.rotor_steps_outside_bench / (4 * self.steps)
        return r


def run_sampling(profile, backend, dt_s):
    if not callable(getattr(backend, "step_with_drag", None)):
        raise ValueError("Sampling flight needs a native backend with support for a world-frame drag force")
    mission = SamplingFlight(profile, dt_s)
    state = backend.state()
    # A grounded aircraft already inside its return margin can stay powered down.
    # Once airborne, every outcome still requires native dynamics and contact.
    margin = mission.return_budget(state, profile.takeoff_mass_kg)
    if state.contact and margin:
        mission.last = state
        mission.return_margins = margin
        mission.return_reason = margin["reason"]
        mission.end_reason = "held on pad at initial reserve check"
        return mission.report()
    while not mission.done:
        backend.step_with_drag(*mission.act(state))
        state = backend.state()
        mission.observe(state)
    return mission.report()

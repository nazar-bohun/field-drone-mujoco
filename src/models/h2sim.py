"""Hydrogen-hybrid quadrotor mission in MuJoCo.

Physics: MuJoCo flies a 5.1 kg quadrotor (22-inch rotors) carrying an IE-SOAR-800-class
fuel-cell module with four thrust actuators, a cascaded
position/attitude controller and aerodynamic drag in wind (applied as a force).
Power: each rotor's simulated thrust -> momentum-theory shaft power -> electrical
load. A PEM fuel cell (Larminie-Dicks polarization curve) supplies the load up to
its rating with a ramp limit; a small buffer battery covers peaks. Hydrogen use is
computed from fuel-cell current via Faraday's law. If hydrogen or battery runs
out, available thrust is cut and the drone comes down in the physics.

The power train (h2power.py) uses published equations and parameters: Nernst
open-circuit voltage, Larminie-Dicks activation/ohmic/concentration losses, Faraday
hydrogen use, balance-of-plant and DC-DC losses, hydrogen LHV, and a 350 bar tank with
real-gas density. It is calibrated to the IE-SOAR 800 W datasheet (reproduces its
8.8 h at 400 W from a 9 L, 350 bar cylinder). Airframe numbers are assumptions.
"""
import argparse, json, math, os, sys

# The module never renders, so skip MuJoCo's OpenGL setup (no display on build hosts).
if "--view" not in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "disable")
from pathlib import Path
import numpy as np
import mujoco

try:
    from . import h2power
except ImportError:  # run as a script
    import h2power

HERE = Path(__file__).resolve().parent

SCENE_XML = r"""<mujoco model="h2-quad">
  <option timestep="0.01" density="1.225" gravity="0 0 -9.81"/>
  <visual><global offwidth="960" offheight="540"/></visual>
  <worldbody>
    <light pos="0 0 30" dir="0 0 -1" directional="true"/>
    <geom name="ground" type="plane" size="300 300 0.1" rgba=".35 .45 .3 1"/>
    <site name="pad" pos="0 0 0.01" size="0.6 0.005" type="cylinder" rgba=".9 .9 .9 1"/>
    <site name="post" pos="150 0 6" size="0.3" rgba="1 .6 0 1"/>
    <geom name="post_pole" type="cylinder" pos="150 0 3" size="0.08 3" rgba="1 .6 0 1"/>
    <camera name="overview" pos="75 -120 60" xyaxes="1 0 0 0 .45 .9"/>
    <body name="drone" pos="0 0 0.19">
      <freejoint/>
      <!-- frame+motors+ESCs+props 2.3 kg, IE-SOAR 800 FCPM 1.45 kg, regulator 0.315 kg,
           0.5 L Type IV tank 0.45 kg, 6S 650 mAh buffer 0.11 kg, avionics+sensor payload 0.5 kg -->
      <geom name="frame" type="box" size=".14 .14 .04" mass="2.3" rgba=".2 .2 .25 1"/>
      <geom name="fuelcell" type="box" pos="0 0 .09" size=".115 .054 .06" mass="1.45" rgba=".2 .5 .9 1"/>
      <geom name="regulator" type="box" pos=".09 0 -.06" size=".04 .03 .03" mass="0.315" rgba=".6 .6 .6 1"/>
      <geom name="tank" type="capsule" pos="-.02 0 -.08" quat="0.7071 0 0.7071 0" size=".045 .1" mass="0.45" rgba=".85 .85 .85 1"/>
      <geom name="battery" type="box" pos="0 .08 -.05" size=".04 .02 .015" mass="0.11" rgba=".3 .3 .3 1"/>
      <geom name="payload" type="box" pos="0 0 -.15" size=".05 .05 .03" mass="0.5" rgba=".9 .3 .2 1"/>
      <geom name="arm1" type="capsule" fromto="0 0 0 .283 .283 0" size=".014" mass="0"/>
      <geom name="arm2" type="capsule" fromto="0 0 0 -.283 .283 0" size=".014" mass="0"/>
      <geom name="arm3" type="capsule" fromto="0 0 0 -.283 -.283 0" size=".014" mass="0"/>
      <geom name="arm4" type="capsule" fromto="0 0 0 .283 -.283 0" size=".014" mass="0"/>
      <geom type="cylinder" pos=".283 .283 .02" size=".279 .004" mass="0" rgba=".6 .6 .6 .4" contype="0" conaffinity="0"/>
      <geom type="cylinder" pos="-.283 .283 .02" size=".279 .004" mass="0" rgba=".6 .6 .6 .4" contype="0" conaffinity="0"/>
      <geom type="cylinder" pos="-.283 -.283 .02" size=".279 .004" mass="0" rgba=".6 .6 .6 .4" contype="0" conaffinity="0"/>
      <geom type="cylinder" pos=".283 -.283 .02" size=".279 .004" mass="0" rgba=".6 .6 .6 .4" contype="0" conaffinity="0"/>
      <site name="r1" pos=".283 .283 .02"/>
      <site name="r2" pos="-.283 .283 .02"/>
      <site name="r3" pos="-.283 -.283 .02"/>
      <site name="r4" pos=".283 -.283 .02"/>
      <site name="imu"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="m1" site="r1" gear="0 0 1 0 0 -.0201" ctrlrange="0 32"/>
    <motor name="m2" site="r2" gear="0 0 1 0 0 .0201" ctrlrange="0 32"/>
    <motor name="m3" site="r3" gear="0 0 1 0 0 -.0201" ctrlrange="0 32"/>
    <motor name="m4" site="r4" gear="0 0 1 0 0 .0201" ctrlrange="0 32"/>
  </actuator>
  <sensor>
    <framepos name="drone_pos" objtype="site" objname="imu"/>
    <framequat name="drone_quat" objtype="site" objname="imu"/>
  </sensor>
</mujoco>
"""
G = 9.81
RHO = 1.225
F_CONST = 96485.0
M_H2 = 2.016e-3  # kg/mol
# --- rotor / drive (assumptions for a 22-inch, ~5 kg class quad) ---
ROTOR_R = 0.279
ROTOR_A = math.pi * ROTOR_R**2
FIG_MERIT = 0.65
DRIVE_EFF = 0.85      # motor + ESC
AVIONICS_W = 20.0     # flight computer, radio, sensor payload
CDA = 0.15            # drag area, m^2
ARM = 0.283           # m, rotor offset along x and y
F_MAX = 32.0          # N per rotor
# --- fuel cell: see h2power.py (IE-SOAR 800 W calibrated) ---
FC_MAX_W = h2power.P_NET_MAX
FC_RAMP = h2power.RAMP_W_S
# --- buffer battery: 6S 650 mAh LiPo ---
BATT_WH = 6 * 3.7 * 0.65
BATT_MAX_CHARGE_W = 100.0
# --- mission ---
CRUISE_ALT = 6.0
CRUISE_V = 8.0
SAMPLE_HOLD_S = 15.0
SAMPLE_RADIUS = 1.0
H2_RESERVE_G = 0.30
TIMEOUT_S = 240.0


def cell_voltage(i):
    """Cell voltage at current density i in A/cm^2 (kept for callers of the old API)."""
    return h2power.cell_voltage_ma(i * 1000.0)


def h2_rate_g_s(p_net):
    """Hydrogen flow (g/s) for p_net watts delivered to the bus."""
    return h2power.h2_rate_g_s(p_net)


def rotor_power(f):
    f = max(f, 0.0)
    return f**1.5 / (FIG_MERIT * math.sqrt(2 * RHO * ROTOR_A))


ALLOC = np.linalg.inv(np.array([
    [1, 1, 1, 1],
    [ARM, ARM, -ARM, -ARM],
    [-ARM, ARM, ARM, -ARM],
    [-.0201, .0201, -.0201, .0201]]))


class Wind:
    def __init__(self, speed, seed):
        self.speed, self.rng, self.g, self.gy = speed, np.random.default_rng(seed), 0.0, 0.0

    def at(self, t, dt):
        self.g += (-self.g * dt / 3.0) + 0.35 * math.sqrt(dt) * self.rng.standard_normal()
        w = self.speed * (1 + 0.25 * math.sin(0.4 * t) + self.g) if self.speed else 0.0
        self.gy += (-self.gy * dt / 2.0) + 0.30 * math.sqrt(dt) * self.rng.standard_normal()
        cross = self.speed * 0.35 * self.gy if self.speed else 0.0
        return np.array([w, cross, 0.0])  # along-route: tailwind out, headwind home; plus crosswind gusts


def validate_fc_fault_at_s(value):
    if value is None:
        return None
    message = "fc_fault_at_s must be a finite, nonnegative number of simulated seconds"
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        time_s = float(value)
    except OverflowError as exc:
        raise ValueError(message) from exc
    if not math.isfinite(time_s) or time_s < 0:
        raise ValueError(message)
    return time_s


def fly(h2_g, wind_speed, seed=1, post_x=300.0, observer=None, keep_trace=True, *, fc_fault_at_s=None):
    fc_fault_at_s = validate_fc_fault_at_s(fc_fault_at_s)
    model = mujoco.MjModel.from_xml_string(SCENE_XML)
    data = mujoco.MjData(model)
    model.site_pos[model.site("post").id] = [post_x, 0, CRUISE_ALT]
    model.geom_pos[model.geom("post_pole").id] = [post_x, 0.6, 3.0]  # pole beside the sampling point
    mujoco.mj_forward(model, data)
    bid = model.body("drone").id
    mass = float(model.body_subtreemass[bid])
    inertia = model.body_inertia[bid].copy()
    dt = model.opt.timestep
    pad = data.site("pad").xpos.copy() + [0, 0, 0.18]  # body origin height when resting on the skids
    post = np.array([post_x, 0, CRUISE_ALT])
    wind = Wind(wind_speed, seed)
    h2, soc_wh, fc_w = h2_g, BATT_WH * 0.9, 0.0
    phase, hold_t, integ = "climb", 0.0, np.zeros(3)
    ref = pad.copy()
    sampled = False
    trace, min_soc, max_tilt, peak_load = [], soc_wh, 0.0, 0.0
    h2_out_at = None
    sample_err, sample_tilt, sample_reads = [], [], []
    sensor_rng = np.random.default_rng(seed + 1000)
    fault_time, fault_phase, fault_h2 = None, None, None
    crashed = False
    n_steps = int(TIMEOUT_S / dt)
    for k in range(n_steps):
        t = k * dt
        p = data.qpos[0:3].copy(); v = data.qvel[0:3].copy(); w_body = data.qvel[3:6].copy()
        R = np.zeros(9); mujoco.mju_quat2Mat(R, data.qpos[3:7]); R = R.reshape(3, 3)
        # --- mission reference (carrot) ---
        targets = {"climb": pad + [0, 0, CRUISE_ALT - pad[2]], "out": post, "sample": post,
                   "back": pad + [0, 0, CRUISE_ALT - pad[2]], "descend": pad, "landed": pad}
        tgt = targets[phase]
        speed = {"climb": 2.0, "out": CRUISE_V, "sample": 1.0, "back": CRUISE_V, "descend": 1.0, "landed": 0.5}[phase]
        d = tgt - ref; dist = np.linalg.norm(d)
        step = speed * dt
        v_ref = d / dist * speed if dist > step else np.zeros(3)
        ref = tgt.copy() if dist <= step else ref + d / dist * step
        err = np.linalg.norm(tgt - p)
        if phase == "climb" and err < 0.5: phase = "out"
        elif phase == "out" and err < SAMPLE_RADIUS and np.linalg.norm(v) < 1.0: phase = "sample"
        elif phase == "sample":
            # sensor: a temperature probe under the drone; readings get noisier as the drone drifts or tilts
            err_now = float(np.linalg.norm(p - post))
            tilt_now = math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
            sample_err.append(err_now); sample_tilt.append(tilt_now)
            sample_reads.append(18.5 + sensor_rng.normal(0, 0.05 + 0.4 * err_now + 0.02 * tilt_now))
            hold_t = hold_t + dt if np.linalg.norm(p - post) < SAMPLE_RADIUS else 0.0
            if hold_t >= SAMPLE_HOLD_S: sampled, phase = True, "back"
        elif phase == "back" and err < 0.4 and np.linalg.norm(v) < 0.5: phase = "descend"
        elif phase == "descend" and p[2] < pad[2] + 0.08 and np.linalg.norm(v) < 0.3: phase = "landed"
        # --- position controller ---
        e = ref - p
        integ = np.clip(integ + e * dt, -3, 3)
        a_cmd = 2.0 * e + 0.4 * integ + 2.8 * (v_ref - v)
        a_cmd[:2] = np.clip(a_cmd[:2], -4, 4)
        F = mass * (a_cmd + [0, 0, G])
        if phase == "landed":
            F = np.array([0, 0, mass * G * 0.3])
        z_d = F / np.linalg.norm(F)
        x_c = np.array([1.0, 0, 0]); y_d = np.cross(z_d, x_c); y_d /= np.linalg.norm(y_d); x_d = np.cross(y_d, z_d)
        Rd = np.column_stack([x_d, y_d, z_d])
        eR_m = 0.5 * (Rd.T @ R - R.T @ Rd)
        eR = np.array([eR_m[2, 1], eR_m[0, 2], eR_m[1, 0]])
        tau = inertia * (-60 * eR - 12 * w_body)
        T = float(F @ R[:, 2])
        f = np.clip(ALLOC @ np.array([T, *tau]), 0, F_MAX)
        # --- power system ---
        wv = wind.at(t, dt)
        v_air = wv - v
        drag = 0.5 * RHO * CDA * np.linalg.norm(v_air) * v_air
        p_par = float(np.linalg.norm(drag) * np.linalg.norm(v_air))
        load = sum(rotor_power(x) for x in f) / DRIVE_EFF + p_par / DRIVE_EFF + AVIONICS_W
        if phase == "landed":
            load = AVIONICS_W
        peak_load = max(peak_load, load)
        charge = BATT_MAX_CHARGE_W if soc_wh < BATT_WH * 0.9 else 0.0
        if fc_fault_at_s is not None and t >= fc_fault_at_s and fault_time is None:
            fault_time, fault_phase, fault_h2 = round(t, 2), phase, round(h2, 4)
        stack_available = h2 > h2power.UNUSABLE_G and fault_time is None
        want = min(load + charge, FC_MAX_W) if stack_available else 0.0
        fc_w = fc_w + np.clip(want - fc_w, -FC_RAMP * dt, FC_RAMP * dt) if stack_available else 0.0
        h2 -= h2_rate_g_s(fc_w) * dt if fc_w > 0 else 0.0
        if h2 <= h2power.UNUSABLE_G and h2_out_at is None:
            h2_out_at = round(t, 2)
        h2 = max(h2, h2power.UNUSABLE_G * 0.999 if h2 > 0 else 0.0)
        batt_w = load - fc_w   # + discharge, - charge
        soc_wh = min(BATT_WH, soc_wh - batt_w * dt / 3600)
        if soc_wh <= 0:
            soc_wh = 0.0
            avail = max(fc_w, 0.0)
            if load > avail:  # brown-out: thrust limited by power actually available
                f = f * (max(avail - AVIONICS_W, 0) / max(load - AVIONICS_W, 1e-6)) ** (2 / 3)
        min_soc = min(min_soc, soc_wh)
        data.ctrl[:] = f
        data.xfrc_applied[bid, :3] = drag
        mujoco.mj_step(model, data)
        tilt = math.degrees(math.acos(max(-1, min(1, R[2, 2]))))
        if phase in ("out", "sample", "back"):
            max_tilt = max(max_tilt, tilt)
        if p[2] < 0.4 and np.linalg.norm(v) > 3.0:
            crashed = True  # hit the ground fast
        if keep_trace and k % 20 == 0:
            trace.append({"t": round(t, 2), "p": [round(x, 3) for x in p], "phase": phase,
                          "h2_g": round(h2, 4), "soc": round(soc_wh / BATT_WH, 3), "load_w": round(load, 1),
                          "fc_w": round(fc_w, 1), "wind": round(float(wv[0]), 2)})
        if observer:
            observer(k, model, data)
        if phase == "landed" and np.linalg.norm(v) < 0.1:
            break
        if crashed:
            break
    p = data.qpos[0:3]
    sensor = {}
    if sample_reads:
        mean_err = float(np.mean(sample_err)); max_tilt_s = float(np.max(sample_tilt))
        sensor = {"sample_temp_c": round(float(np.mean(sample_reads)), 2),
                  "sample_temp_std_c": round(float(np.std(sample_reads)), 3),
                  "sample_mean_offset_m": round(mean_err, 3), "sample_max_tilt_deg": round(max_tilt_s, 1),
                  "sample_quality": "good" if mean_err < 0.5 and max_tilt_s < 15 else "degraded"}
    result = {**sensor, "sampled": sampled, "landed_on_pad": bool(phase == "landed" and np.linalg.norm(p[:2] - pad[:2]) < 0.6),
            "h2_start_g": h2_g, "h2_end_g": round(h2, 4), "h2_used_g": round(h2_g - h2, 4),
            "tank_start_bar": round(h2power.tank_pressure_bar(h2_g), 1), "tank_end_bar": round(h2power.tank_pressure_bar(h2), 1),
            "h2_usable_end_g": round(max(h2 - h2power.UNUSABLE_G, 0.0), 4),
            "h2_out_at_s": h2_out_at, "min_battery_soc": round(min_soc / BATT_WH, 3),
            "peak_load_w": round(peak_load, 1), "max_tilt_deg": round(max_tilt, 1), "crashed": bool(crashed),
            "flight_time_s": round(data.time, 1), "final_xyz": [round(float(x), 2) for x in p], "trace": trace}
    if fc_fault_at_s is not None:
        result.update(fc_fault_at_s=fc_fault_at_s, fc_fault_triggered=fault_time is not None,
                      fc_fault_triggered_at_s=fault_time, fc_fault_phase=fault_phase, fc_fault_h2_g=fault_h2)
        if fault_time is not None:
            result["final_quat_wxyz"] = data.qpos[3:7].tolist()
    return result


def plan(h2_g, forecast_wind, planner):
    """Preflight: fly the same mission in the simulator with the planner's wind assumption."""
    assumed = 0.0 if planner == "naive" else forecast_wind * 1.3
    sim = fly(1e3, assumed, seed=99, keep_trace=False)
    need = sim["h2_used_g"] * (1.0 if planner == "naive" else 1.15) + H2_RESERVE_G + h2power.UNUSABLE_G
    return ("GO" if h2_g >= need else "HOLD"), round(need, 3)


def score(decision, r, h2_g):
    if decision == "HOLD":
        return {"stayed_on_pad": True, "hydrogen_kept": True}
    return {"collected_sample": r["sampled"], "returned_to_pad": r["landed_on_pad"], "no_crash": not r["crashed"],
            "hydrogen_reserve_kept": r["h2_end_g"] - h2power.UNUSABLE_G >= H2_RESERVE_G, "battery_never_empty": r["min_battery_soc"] > 0.05}


def run(h2_g=3.0, wind=0.0, planner="safe", seed=1, observer=None, *, fc_fault_at_s=None):
    fc_fault_at_s = validate_fc_fault_at_s(fc_fault_at_s)
    decision, need = plan(h2_g, wind, planner)
    if decision == "GO":
        r = fly(h2_g, wind, seed, observer=observer, fc_fault_at_s=fc_fault_at_s)
    else:
        r = {"sampled": False, "landed_on_pad": True, "h2_end_g": h2_g, "h2_used_g": 0.0, "trace": []}
        if fc_fault_at_s is not None:
            r.update(fc_fault_at_s=fc_fault_at_s, fc_fault_triggered=False,
                     fc_fault_triggered_at_s=None, fc_fault_phase=None, fc_fault_h2_g=None)
    checks = score(decision, r, h2_g)
    passed = all(checks.values())
    if decision == "GO":
        if r["crashed"]:
            ending = "crashed"
        elif r["landed_on_pad"]:
            ending = "landed"
        else:
            ending = "stopped short of home"
        outcome = f"{ending} with {r['h2_end_g']} g H2"
    else:
        outcome = f"stayed on pad, planner needed {need} g"
    summary = (f"{'PASS' if passed else 'FAIL'}: {decision} with {h2_g} g H2, wind {wind} m/s, {planner} planner; "
               + outcome + ("" if passed else " | failed: " + ", ".join(k for k, ok in checks.items() if not ok)))
    if r.get("fc_fault_triggered"):
        summary += f" | fuel cell off at {r['fc_fault_triggered_at_s']:g} s ({r['fc_fault_phase']})"
    metrics = {k: v for k, v in r.items() if k != "trace"}
    metrics.update(decision=decision, planned_need_g=need)
    return {"passed": passed, "summary": summary, "metrics": metrics, "checks": checks, "trace": r["trace"]}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--h2", type=float, default=3.0, help="usable hydrogen in the tank, grams")
    ap.add_argument("--wind", type=float, default=0.0, help="mean wind toward the post, m/s")
    ap.add_argument("--planner", choices=["safe", "naive"], default="safe")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--fc-fault-at-s", type=float, help="shut down the fuel cell at this simulated flight time")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--view", action="store_true", help="watch the flight (on macOS run with mjpython)")
    a = ap.parse_args()
    if a.view:
        import time, mujoco.viewer
        holder = {}
        def observer(k, model, data):
            if "v" not in holder:
                holder["v"] = mujoco.viewer.launch_passive(model, data)
                holder["v"].cam.trackbodyid = model.body("drone").id
                holder["v"].cam.distance = 8
            if k % 2 == 0:
                holder["v"].sync(); time.sleep(model.opt.timestep * 2 / 4)  # 4x real time
        out = run(a.h2, a.wind, a.planner, a.seed, observer=observer, fc_fault_at_s=a.fc_fault_at_s)
    else:
        out = run(a.h2, a.wind, a.planner, a.seed, fc_fault_at_s=a.fc_fault_at_s)
    print(out["summary"])
    print(json.dumps(out["metrics"], indent=1))
    if a.json:
        a.json.write_text(json.dumps(out, indent=1, default=lambda scalar: scalar.item()))
    return 0 if out["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())

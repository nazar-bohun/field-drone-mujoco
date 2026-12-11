"""Run the shared calm hover mission using four force actuators on a MuJoCo free body."""
import argparse
import json
from pathlib import Path

import mujoco

if __package__:
    from .common import GRAVITY, Profile, State, run_backend
else:
    from common import GRAVITY, Profile, State, run_backend


class MuJoCoFlight:
    def __init__(self, profile, dt_s=1/60):
        self.sampling = profile.mission_distance_m > 0
        self.rest_z = profile.body_half_height_m
        offset = profile.arm_offset_m
        mounts = [(offset, offset), (-offset, offset), (-offset, -offset), (offset, -offset)]
        sites = "".join(f'<site name="r{i}" pos="{x} {y} 0"/>' for i, (x, y) in enumerate(mounts))
        motors = "".join(f'<motor site="r{i}" gear="0 0 1 0 0 0"/>' for i in range(4))
        width = profile.body_half_width_m
        xml = f"""<mujoco model="HydroDrone calm hover">
          <option timestep="{dt_s}" gravity="0 0 -{GRAVITY}"/>
          <worldbody>
            <geom name="ground" type="plane" size="5 5 .1"/>
            <body name="aircraft" pos="0 0 {self.rest_z}">
              <freejoint/>
              <geom name="hull" type="box" size="{width} {width} {self.rest_z}" mass="{profile.takeoff_mass_kg}"/>
              {sites}
            </body>
          </worldbody><actuator>{motors}</actuator>
        </mujoco>"""
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.body = self.model.body("aircraft").id
        self.ground = self.model.geom("ground").id
        self.inertia_per_kg = self.model.body_inertia[self.body].copy() / profile.takeoff_mass_kg
        self.last_mass = profile.takeoff_mass_kg
        mujoco.mj_forward(self.model, self.data)

    def state(self):
        x, y, z = self.data.qpos[:3]
        contact = any(self.ground in (c.geom1, c.geom2) for c in self.data.contact)
        fields = {}
        if self.sampling:
            fields = dict(vx_m_s=float(self.data.qvel[0]), vy_m_s=float(self.data.qvel[1]),
                          orientation_wxyz=tuple(map(float, self.data.qpos[3:7])),
                          angular_velocity_body_rad_s=tuple(map(float, self.data.qvel[3:6])))
        return State(float(z - self.rest_z), float(self.data.qvel[2]), contact, float(x), float(y), **fields)

    def step_with_drag(self, rotor_forces_n, mass_kg, drag_world_n):
        self.data.xfrc_applied[self.body, :3] = drag_world_n
        self.step(rotor_forces_n, mass_kg)

    def step(self, rotor_forces_n, mass_kg):
        if mass_kg != self.last_mass:
            self.model.body_mass[self.body] = mass_kg
            self.model.body_inertia[self.body] = self.inertia_per_kg * mass_kg
            self.last_mass = mass_kg
        self.data.ctrl[:] = rotor_forces_n
        mujoco.mj_step(self.model, self.data)
        # Position sensors and contacts used by mj_step refer to its input
        # configuration. Refresh geometry for contact at the measured output pose.
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_collision(self.model, self.data)


def run(profile, dt_s=1/60):
    world = MuJoCoFlight(profile, dt_s)
    result = run_backend(profile, world, dt_s)
    result["native_steps"] = round(world.data.time / dt_s)
    result["backend"] = {"engine": "MuJoCo", "mujoco_version": mujoco.__version__, "physics_dt_s": dt_s,
                         "physics_steps": result["native_steps"], "physics_elapsed_s": world.data.time,
                         "integration": "unconstrained free body; four separate local body-frame force actuators",
                         "ground_contact": "native hull-plane contact at the measured output pose",
                         "gravity_m_s2": -GRAVITY, "signed_reaction_torque": False}
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--dt", type=float, default=1/60)
    args = parser.parse_args()
    result = run(Profile.load(args.profile), args.dt)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: result[k] for k in ("backend", "completed", "end_reason", "airborne_s",
                                             "h2_used_g", "minimum_battery_soc", "landing_trigger")}))

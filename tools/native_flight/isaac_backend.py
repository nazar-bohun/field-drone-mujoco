"""Drive a free PhysX body in NVIDIA Isaac Sim 5.x using the shared flight model."""

import argparse
import json
import math
import os
import platform
import sys
from importlib import metadata
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


def rotor_wrench(forces, arm):
    """Body-frame wrench of four upward forces; mount order is (+,+),(-,+),(-,-),(+,-)."""
    if len(forces) != 4 or any(not math.isfinite(f) or f < 0 for f in forces):
        raise ValueError("Four finite, nonnegative rotor forces in newtons are required")
    a, b, c, d = forces
    return (0.0, 0.0, sum(forces)), (arm * (a + b - c - d), arm * (-a + b + c - d), 0.0)


def world_vector_in_body(q, vector):
    """Rotate a world-frame vector by the inverse of a scalar-first unit quaternion."""
    w, x, y, z = map(float, q)
    a, b, c = map(float, vector)
    return (
        (1 - 2*(y*y + z*z))*a + 2*(x*y + w*z)*b + 2*(x*z - w*y)*c,
        2*(x*y - w*z)*a + (1 - 2*(x*x + z*z))*b + 2*(y*z + w*x)*c,
        2*(x*z + w*y)*a + 2*(y*z - w*x)*b + (1 - 2*(x*x + y*y))*c,
    )


def box(stage, path, center, half_sizes, color):
    from pxr import Gf, UsdGeom, Vt

    geom = UsdGeom.Cube.Define(stage, path)
    geom.CreateSizeAttr(2.0)
    geom.AddTranslateOp().Set(Gf.Vec3d(*center))
    geom.AddScaleOp().Set(Gf.Vec3f(*half_sizes))
    geom.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*color)]))
    return geom.GetPrim()


def add_aircraft_visuals(stage, profile):
    """Draw dimensional equipment envelopes and an illustrative mounting layout."""
    from pxr import Gf, Usd, UsdGeom, Vt

    root = "/World/Aircraft/Visuals"
    visuals = UsdGeom.Xform.Define(stage, root)
    visuals.GetPrim().SetDocumentation("Display geometry only. The Hull prim supplies contact geometry.")
    carbon, dark, alloy = (0.11, 0.14, 0.16), (0.07, 0.09, 0.10), (0.68, 0.73, 0.76)
    w, h, arm = profile.body_half_width_m, profile.body_half_height_m, profile.arm_offset_m
    deck_z = -0.55 * h
    for name, angle in (("Arm_A", 45), ("Arm_B", -45)):
        beam = UsdGeom.Xformable(box(stage, f"{root}/{name}", (0, 0, deck_z),
                                     (math.sqrt(2) * arm, w * 0.08, h * 0.08), carbon))
        translate_op, scale_op = beam.GetOrderedXformOps()
        rotate = beam.AddRotateZOp()
        rotate.Set(float(angle))
        beam.SetXformOpOrder([translate_op, rotate, scale_op])
    for i, y in enumerate((-w * 0.60, w * 0.60)):
        box(stage, f"{root}/DeckRail_{i}", (0, y, deck_z), (w * 1.20, 0.008, 0.004), carbon)
        box(stage, f"{root}/LandingSkid_{i}", (0, y, -h + 0.004), (w, 0.007, 0.004), carbon)
        for j, x in enumerate((-w * 0.7, w * 0.7)):
            box(stage, f"{root}/SkidPost_{i}_{j}", (x, y, (-h + deck_z) / 2),
                (0.004, 0.004, (deck_z + h) / 2), alloy)
    for i, x in enumerate((-w * 0.55, w * 0.55)):
        box(stage, f"{root}/DeckCrossbar_{i}", (x, 0, deck_z), (0.007, w, 0.004), carbon)

    # These named profiles identify the actual catalog envelopes. A custom
    # profile without one of these model identifiers gets just the bare frame.
    deck_top = deck_z + 0.004
    if "A300" in profile.name:
        center_y, cell_top = 0.050, deck_top + 0.115
        cell = box(stage, f"{root}/A300", (0, center_y, deck_top + 0.115/2),
                   (0.118/2, 0.122/2, 0.115/2), (0.22, 0.38, 0.50))
        cell.SetDisplayName("H3 Dynamics AEROCELL A300 · 118 × 122 × 115 mm")
        # Thin surface marks distinguish the fuel cell from the carbon frame.
        for i in range(7):
            box(stage, f"{root}/A300Vent_{i}", ((i-3)*0.012, center_y, cell_top + 0.0001),
                (0.0025, 0.043, 0.0001), dark)

    tank_model = None
    if "M10H" in profile.name:
        tank_model, length, diameter = "Luxfer_M10H", 0.281, 0.087
    elif "HDRX-005-H2" in profile.name:
        tank_model, length, diameter = "MEYER_HDRX_005_H2", 0.190, 0.080
    if tank_model:
        radius = diameter / 2
        tank_center = Gf.Vec3d(0, -0.069, deck_top + radius)
        tank = UsdGeom.Capsule.Define(stage, f"{root}/{tank_model}")
        tank.CreateAxisAttr(UsdGeom.Tokens.x)
        tank.CreateRadiusAttr(radius)
        tank.CreateHeightAttr(length - diameter)  # USD's height excludes the hemispheres
        tank.CreateExtentAttr(Vt.Vec3fArray([(-length/2, -radius, -radius), (length/2, radius, radius)]))
        tank.AddTranslateOp().Set(tank_center)
        tank.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(0.74, 0.79, 0.70)]))
        tank.GetPrim().SetDisplayName(f"{tank_model.replace('_', ' ')} · {diameter*1000:.0f} × {length*1000:.0f} mm")
        for i, sign in enumerate((-1, 1)):
            band = UsdGeom.Cylinder.Define(stage, f"{root}/TankBand_{i}")
            band.CreateAxisAttr(UsdGeom.Tokens.x)
            band.CreateHeightAttr(0.008)
            band.CreateRadiusAttr(radius + 0.0007)
            band.AddTranslateOp().Set(tank_center + Gf.Vec3d(sign*(length - diameter)*0.32, 0, 0))
            band.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*carbon)]))

    for i, (x, y) in enumerate(((arm, arm), (-arm, arm), (-arm, -arm), (arm, -arm))):
        hub = UsdGeom.Cylinder.Define(stage, f"{root}/Motor_{i+1}")
        hub.CreateRadiusAttr(0.019)
        hub.CreateHeightAttr(0.028)
        hub.AddTranslateOp().Set(Gf.Vec3d(x, y, deck_z + 0.014))
        hub.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*alloy)]))
        # Blade silhouettes show the configured radius. They do not encode RPM.
        radius = profile.rotor_radius_m
        blade = UsdGeom.Mesh.Define(stage, f"{root}/Propeller_{i+1}")
        shape = [(0, -.025), (.72, -.095), (1, -.037), (.94, .017), (.40, .075), (0, .025)]
        points = [(s*radius*a, s*radius*b, 0) for s in (-1, 1) for a, b in shape]
        blade.CreatePointsAttr(Vt.Vec3fArray(points))
        blade.CreateFaceVertexCountsAttr([6, 6])
        blade.CreateFaceVertexIndicesAttr(list(range(12)))
        blade.CreateDoubleSidedAttr(True)
        blade.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        blade.AddTranslateOp().Set(Gf.Vec3d(x, y, deck_z + .030))
        blade.AddRotateZOp().Set(float(20 + 38*i))
        blade.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*dark)]))

    camera = UsdGeom.Camera.Define(stage, f"{root}/HardwareCamera")
    camera.CreateFocalLengthAttr(34)
    camera.CreateHorizontalApertureAttr(36)
    camera.CreateVerticalApertureAttr(24)
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.02, 500.0))
    eye, center, up = Gf.Vec3d(0.67, -0.94, 0.65), Gf.Vec3d(0, 0, 0), Gf.Vec3d(0, 0, 1)
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, center, up).GetInverse())
    for prim in Usd.PrimRange(visuals.GetPrim()):
        prim.SetCustomDataByKey("visualOnly", True)


def make_geometry(stage, profile, height):
    from pxr import Gf, UsdGeom

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    site = profile.mission_distance_m
    ground = box(stage, "/World/Ground", (site/2, 0, -0.05), (site/2 + 15, 15, 0.05), (0.30, 0.40, 0.33))
    if site > 0:
        # Visual landmarks have no collision or sensor side effects.
        box(stage, "/World/HomePad", (0, 0, 0.001), (0.8, 0.8, 0.001), (0.12, 0.45, 0.85))
        box(stage, "/World/SampleSite", (site, 0, 0.001), (0.8, 0.8, 0.001), (0.85, 0.12, 0.65))
    body = UsdGeom.Xform.Define(stage, "/World/Aircraft")
    translate = body.AddTranslateOp()
    translate.Set(Gf.Vec3d(0, 0, height))
    orient = body.AddOrientOp()
    orient.Set(Gf.Quatf(1.0, Gf.Vec3f(0)))
    w, h = profile.body_half_width_m, profile.body_half_height_m
    hull = box(stage, "/World/Aircraft/Hull", (0, 0, 0), (w, w, h), (0.85, 0.35, 0.12))
    UsdGeom.Imageable(hull).MakeInvisible()
    add_aircraft_visuals(stage, profile)
    return ground, body.GetPrim(), hull, translate, orient


class IsaacBackend:
    """SI units; PhysX integrates all positions and resolves ground contact."""

    def __init__(self, profile, dt, smoke=False, retain_poses=False):
        import numpy as np
        from isaacsim.core.api import World
        from isaacsim.core.prims import RigidPrim
        from pxr import PhysxSchema, UsdPhysics

        self.dt, self.profile = dt, profile
        self.world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=dt, backend="numpy", device="cpu")
        initial_height = profile.body_half_height_m + (1.5 if smoke else 0.005)
        ground, body, hull, _, _ = make_geometry(self.world.stage, profile, initial_height)
        self.world.get_physics_context().set_gravity(-9.81)
        UsdPhysics.CollisionAPI.Apply(ground)
        UsdPhysics.CollisionAPI.Apply(hull)
        UsdPhysics.RigidBodyAPI.Apply(body)
        UsdPhysics.MassAPI.Apply(body).CreateMassAttr(float(profile.takeoff_mass_kg))
        rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(body)
        rigid.CreateLinearDampingAttr(0.0)
        rigid.CreateAngularDampingAttr(0.0)
        self.body = self.world.scene.add(RigidPrim(
            prim_paths_expr="/World/Aircraft", name="flight_body",
            track_contact_forces=True, prepare_contact_sensors=True, reset_xform_properties=False,
        ))
        self.world.reset()
        self.mass_kg = float(np.float32(profile.takeoff_mass_kg))
        self.inertia_per_kg = self.body.get_inertias().copy() / self.mass_kg
        self._clock_origin = self.world.current_time
        self._poses = [] if retain_poses else None
        self._tick = 0
        if not smoke:
            for _ in range(max(4, math.ceil(0.5 / dt))):
                self.world.step(render=False)
            if not self.contact():
                raise RuntimeError("PhysX did not report resting contact between the aircraft and ground.")
        self._clock_origin = float(self.world.current_time)
        self.rest_z = (profile.body_half_height_m if smoke else float(self.pose()[0][2]))
        if not np.isclose(float(np.asarray(self.body.get_masses()).flat[0]), self.mass_kg, rtol=1e-4):
            raise RuntimeError("Native aircraft mass differs from the requested launch mass.")
        if self._poses is not None:
            self._record_pose(*self.pose())

    def pose(self):
        p, q = self.body.get_world_poses()
        return p[0], q[0]

    def contact(self):
        import numpy as np

        # Only the hull and the ground have collision geometry in this scene.
        net = self.body.get_net_contact_forces(dt=self.dt)
        return bool(np.linalg.norm(net[0]) > 1e-5)

    def state(self):
        from tools.native_flight.common import State

        p, q = self.pose()
        velocity = self.body.get_velocities()[0]
        flight_state = {}
        if self.profile.mission_distance_m > 0:
            flight_state = dict(vx_m_s=float(velocity[0]), vy_m_s=float(velocity[1]),
                                orientation_wxyz=tuple(map(float, q)),
                                angular_velocity_body_rad_s=world_vector_in_body(q, velocity[3:6]))
        return State(z_m=float(p[2]) - self.rest_z, vz_m_s=float(velocity[2]), contact=self.contact(),
                     x_m=float(p[0]), y_m=float(p[1]), **flight_state)

    def _record_pose(self, p, q):
        time = float(self.world.current_time) - self._clock_origin
        if not self._poses or self._poses[-1][0] != time:
            self._poses.append((time, list(map(float, p)), list(map(float, q))))

    def step(self, rotor_forces_n, mass_kg):
        self._force_step(rotor_forces_n, mass_kg, None)

    def step_with_drag(self, rotor_forces_n, mass_kg, drag_world_n):
        _, q = self.pose()
        self._force_step(rotor_forces_n, mass_kg, world_vector_in_body(q, drag_world_n))

    def _force_step(self, rotor_forces_n, mass_kg, drag_body_n):
        import numpy as np

        if not math.isfinite(mass_kg) or mass_kg <= 0.0:
            raise ValueError("Native aircraft mass must be finite and positive")
        representable_mass = float(np.float32(mass_kg))
        if representable_mass != self.mass_kg:
            self.body.set_masses(np.array([representable_mass], dtype=np.float32))
            self.body.set_inertias(self.inertia_per_kg * representable_mass)
            self.mass_kg = representable_mass
        force, torque = rotor_wrench(rotor_forces_n, self.profile.arm_offset_m)
        if drag_body_n is not None:
            force = tuple(a + b for a, b in zip(force, drag_body_n))
        # A single body-local wrench is exactly the sum of the four mounting-point
        # forces. PhysX receives one call per tick, as in Viam's Isaac body adapter.
        self.body.apply_forces_and_torques_at_pos(
            forces=np.asarray([force], dtype=np.float32), torques=np.asarray([torque], dtype=np.float32),
            is_global=False,
        )
        self.world.step(render=False)
        self._tick += 1
        if self._tick % 3600 == 0:
            p, _ = self.pose()
            elapsed = float(self.world.current_time) - self._clock_origin
            print(f"Native flight {elapsed:.1f} s, XYZ ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) m", flush=True)
        if self._poses is not None and self._tick % max(1, round(0.2 / self.dt)) == 0:
            self._record_pose(*self.pose())

    def save_animation(self, target):
        from pxr import Gf, Usd, UsdGeom, UsdLux

        if self._poses is None:
            raise RuntimeError("Pose recording was not enabled")
        self._record_pose(*self.pose())
        target.parent.mkdir(parents=True, exist_ok=True)
        stage = Usd.Stage.CreateInMemory()
        _, _, _, translate, orient = make_geometry(stage, self.profile, self.rest_z)
        stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
        camera = UsdGeom.Camera.Define(stage, "/World/Camera")
        camera.CreateFocalLengthAttr(32)
        camera.CreateHorizontalApertureAttr(36)
        camera.CreateVerticalApertureAttr(24)
        eye, center, up = Gf.Vec3d(8, -10, 5), Gf.Vec3d(0, 0, 3), Gf.Vec3d(0, 0, 1)
        camera_transform = camera.AddTransformOp()
        camera_transform.Set(Gf.Matrix4d().SetLookAt(eye, center, up).GetInverse())
        UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(650.0)
        stage.SetFramesPerSecond(24.0)
        stage.SetTimeCodesPerSecond(24.0)
        stage.SetStartTimeCode(0.0)
        for t, p, q in self._poses:
            stamp = Usd.TimeCode(t * 24)
            translate.Set(Gf.Vec3d(*p), stamp)
            orient.Set(Gf.Quatf(q[0], Gf.Vec3f(*q[1:])), stamp)
            if self.profile.mission_distance_m > 0:
                offset = Gf.Vec3d(p[0], p[1], 0.)
                camera_transform.Set(Gf.Matrix4d().SetLookAt(eye+offset, center+offset, up).GetInverse(), stamp)
        stage.SetEndTimeCode(self._poses[-1][0] * 24)
        if not stage.GetRootLayer().Export(str(target)):
            raise RuntimeError("Failed to export measured USD animation")


def smoke_check(backend):
    profile, dt = backend.profile, backend.dt
    z_before = float(backend.pose()[0][2])
    initial_vz = float(backend.body.get_velocities()[0, 2])
    n = max(2, round(0.2 / dt))
    for _ in range(n):
        backend.step([0.0] * 4, profile.takeoff_mass_kg)
    z_after = float(backend.pose()[0][2])
    vz = float(backend.body.get_velocities()[0, 2])
    initial_roll_rate = float(backend.body.get_velocities()[0, 3])
    for _ in range(2):
        backend.step([profile.takeoff_mass_kg * 2.0, 0.0, 0.0, 0.0], profile.takeoff_mass_kg)
    roll_rate = float(backend.body.get_velocities()[0, 3])
    acceleration = (vz - initial_vz) / (n * dt)
    return {
        "test": "native gravity and asymmetric rotor response",
        "passed": z_after < z_before and abs(acceleration + 9.81) < 0.4 and roll_rate > initial_roll_rate + 1e-3,
        "motors_off_duration_s": n * dt, "observed_vertical_acceleration_m_s2": acceleration,
        "motors_off_drop_m": z_before - z_after, "roll_rate_before_rad_s": initial_roll_rate,
        "roll_rate_after_positive_y_rotor_rad_s": roll_rate,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--dt", type=float, default=1.0 / 60.0)
    parser.add_argument("--smoke", action="store_true", help="check actual free fall and off-centre thrust")
    parser.add_argument("--usd", type=Path, help="export a visual-only USD animation from measured native poses")
    args = parser.parse_args()
    if not math.isfinite(args.dt) or args.dt <= 0 or args.dt > 0.05:
        parser.error("--dt must be positive and no larger than 0.05 simulated seconds")
    # SimulationApp forwards every unconsumed process argument to Kit. The
    # paths and switches above belong to the experiment, not the Kit launcher.
    del sys.argv[1:]
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "multi_gpu": False, "disable_viewport_updates": True})
    try:
        from tools.native_flight.common import Profile, run_backend

        profile = Profile.load(args.profile)
        backend = IsaacBackend(profile, args.dt, smoke=args.smoke, retain_poses=bool(args.usd))
        result = smoke_check(backend) if args.smoke else run_backend(profile, backend, dt_s=args.dt)
        try:
            version = metadata.version("isaacsim")
        except metadata.PackageNotFoundError:
            from isaacsim.core.version import get_version
            version = get_version()[0] or "unknown"
        result["backend"] = {
            "engine": "NVIDIA Isaac Sim / PhysX", "integration": "standalone Kit, synchronous force steps",
            "isaacsim_version": version, "platform": platform.platform(),
            "physics_dt_s": args.dt, "physics_steps": backend._tick,
            "physics_elapsed_s": float(backend.world.current_time) - backend._clock_origin,
            "ground_contact": "native net contact force on aircraft in a ground-only collision scene",
            "gravity_m_s2": -9.81, "solver_device": "cpu", "signed_reaction_torque": False,
        }
        if args.usd:
            try:
                backend.save_animation(args.usd)
                result["backend"]["measured_pose_animation"] = args.usd.name
                result["backend"]["animation_camera"] = "/World/Camera"
                result["backend"]["hardware_camera"] = "/World/Aircraft/Visuals/HardwareCamera"
            except Exception as exc:
                result["backend"]["animation_export_error"] = f"{type(exc).__name__}: {exc}"
        args.out.parent.mkdir(parents=True, exist_ok=True)
        temp = args.out.with_name(f".{args.out.name}.{os.getpid()}.tmp")
        temp.write_text(json.dumps(result, allow_nan=False, indent=2) + "\n")
        temp.replace(args.out)
        print(f"Isaac report saved to {args.out}", flush=True)
    finally:
        app.close()
    return 1 if args.smoke and not result["passed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())

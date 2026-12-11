"""scene-visuals: draws the Sim Jam scene in Viam's 3D SCENE tab.

A world state store service. It reads the drone prop's live pose from the
mujoco-sim world (`get_prop_pose`) and publishes it, the static props
(pads, water, post, marker) and a short flight trail as transforms, so the
3D SCENE tab shows the drone flying during a run. It only reads the world and
never changes it, so it can't affect a test result.

Config attributes:
  world:      mujoco-sim world component name (default "sim-world")
  drone_prop: prop to follow (default "drone")
  drone_size: [x, y, z] metres (default [0.15, 0.11, 0.07])
  props:      static boxes to draw: [{"name", "position" [m], "scale" [m], "color" [0..1 rgb]}]
  poll_s:     drone poll interval in seconds (default 0.1)
"""

import asyncio
import base64
from google.protobuf.field_mask_pb2 import FieldMask
import hashlib
import math
import time
from typing import Any, AsyncGenerator, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

from google.protobuf.struct_pb2 import Struct
from typing_extensions import Self
from viam.components.generic import Generic as GenericComponent
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import Capsule, Geometry, Mesh, Pose, PoseInFrame, RectangularPrism, ResourceName, Sphere, Transform, Vector3
from viam.proto.service.worldstatestore import StreamTransformChangesResponse, TransformChangeType
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.worldstatestore import WorldStateStore
from viam.utils import ValueTypes, struct_to_dict

LOGGER = getLogger(__name__)

DEFAULT_PROPS = [
    {"name": "ground", "position": [0.33, 0.3, -0.003], "scale": [1.6, 1.15, 0.004], "color": [0.42, 0.5, 0.36]},
    {"name": "home-pad", "position": [0, 0, 0.005], "scale": [0.27, 0.25, 0.01], "color": [0.1, 0.48, 0.31]},
    {"name": "observation-pad", "position": [0.6, 0, 0.005], "scale": [0.27, 0.25, 0.01], "color": [0.1, 0.31, 0.52]},
    {"name": "water", "position": [0.34, 0.48, 0.003], "scale": [1.32, 0.35, 0.006], "color": [0.04, 0.47, 0.53]},
    {"name": "opposite-bank", "position": [0.34, 0.69, 0.025], "scale": [1.32, 0.08, 0.05], "color": [0.25, 0.42, 0.22]},
    {"name": "shade-post", "position": [0.42, 0.19, 0.145], "scale": [0.045, 0.19, 0.29], "color": [0.52, 0.4, 0.26]},
    {"name": "marker", "position": [0.6, 0.19, 0.07], "scale": [0.09, 0.055, 0.14], "color": [1, 0.01, 0.93]},
]
DRONE_COLOR = [0.96, 0.52, 0.08]
TRAIL_COLOR = [1.0, 0.85, 0.2]
TRAIL_MAX = 100
UPDATE_PATHS = ["pose_in_observer_frame", "physical_object", "metadata"]
TRAIL_STEP_M = 0.015  # add a trail dot every 1.5 cm of scene travel


def _uuid(name: str) -> bytes:
    return hashlib.md5(("h2-drone/" + name).encode()).digest()


def _meta(rgb, opacity=255) -> Struct:
    s = Struct()
    s.update({"colors": base64.b64encode(bytes(int(max(0, min(1, c)) * 255) for c in rgb)).decode(),
              "opacities": base64.b64encode(bytes([opacity])).decode()})
    return s


def quat_to_ov_deg(w, x, y, z) -> Tuple[float, float, float, float]:
    """Unit quaternion -> Viam orientation vector (ox, oy, oz, theta in degrees), as rdk spatialmath.QuatToOV."""
    def mul(a, b):
        aw, ax, ay, az = a; bw, bx, by, bz = b
        return (aw*bw - ax*bx - ay*by - az*bz, aw*bx + ax*bw + ay*bz - az*by,
                aw*by - ax*bz + ay*bw + az*bx, aw*bz + ax*by - ay*bx + az*bw)
    n = math.sqrt(w*w + x*x + y*y + z*z) or 1.0
    q = (w/n, x/n, y/n, z/n); qc = (q[0], -q[1], -q[2], -q[3])
    nx = mul(mul(q, (0, -1, 0, 0)), qc)[1:]
    nz = mul(mul(q, (0, 0, 0, 1)), qc)[1:]
    if 1 - abs(nz[2]) > 1e-4:
        def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        def dot(a, b): return sum(i*j for i, j in zip(a, b))
        def norm(a): return math.sqrt(dot(a, a)) or 1.0
        n1 = cross(nz, nx); n2 = cross(nz, (0, 0, 1))
        c = max(-1.0, min(1.0, dot(n1, n2) / (norm(n1) * norm(n2))))
        th = math.acos(c)
        if th > 1e-4:
            if dot(nz, cross(n1, n2)) < 0:
                th = -th
        else:
            th = 0.0
    else:
        th = -math.atan2(nx[1], -nx[0]) if nz[2] >= 0 else -math.atan2(nx[1], nx[0])
    return nz[0], nz[1], nz[2], math.degrees(th)


def _box(name, pos_m, size_m, rgb, quat=(1, 0, 0, 0), opacity=255) -> Transform:
    ox, oy, oz, th = quat_to_ov_deg(*quat)
    pose = Pose(x=pos_m[0]*1000, y=pos_m[1]*1000, z=pos_m[2]*1000, o_x=ox, o_y=oy, o_z=oz, theta=th)
    geom = Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=size_m[0]*1000, y=size_m[1]*1000, z=size_m[2]*1000)),
                    label=name)
    return Transform(reference_frame=name, pose_in_observer_frame=PoseInFrame(reference_frame="world", pose=pose),
                     physical_object=geom, uuid=_uuid(name), metadata=_meta(rgb, opacity))


def _dot(name, pos_m, rgb) -> Transform:
    pose = Pose(x=pos_m[0]*1000, y=pos_m[1]*1000, z=pos_m[2]*1000, o_z=1)
    geom = Geometry(center=Pose(o_z=1), sphere=Sphere(radius_mm=2.5), label=name)
    return Transform(reference_frame=name, pose_in_observer_frame=PoseInFrame(reference_frame="world", pose=pose),
                     physical_object=geom, uuid=_uuid(name), metadata=_meta(rgb, 170))


def _part(name, pos_m, geom, rgb, opacity=255, o=(0, 0, 1), th=0.0) -> Transform:
    pose = Pose(x=pos_m[0]*1000, y=pos_m[1]*1000, z=pos_m[2]*1000, o_x=o[0], o_y=o[1], o_z=o[2], theta=th)
    geom.label = name
    return Transform(reference_frame=name, pose_in_observer_frame=PoseInFrame(reference_frame="world", pose=pose),
                     physical_object=geom, uuid=_uuid(name), metadata=_meta(rgb, opacity))


_MESH_CACHE: Dict[float, bytes] = {}
MESH_FILE = __import__("pathlib").Path(__file__).with_name("x2_mesh_m.ply")
X2_ROTORS = [(-0.1391, -0.1796, -0.0545), (-0.1391, 0.1804, -0.0545), (0.1409, 0.1804, -0.0245), (0.1409, -0.1796, -0.0245)]
MESH_SPAN_M = 0.641          # Skydio X2 mesh rotor-tip span (y) in metres, from MuJoCo Menagerie (Apache-2.0)


def _x2_mesh(span_m: float) -> Optional[bytes]:
    """The X2 airframe as a binary PLY in metres, scaled to the drawn span."""
    if span_m in _MESH_CACHE:
        return _MESH_CACHE[span_m]
    try:
        import struct
        raw = MESH_FILE.read_bytes()
        head_end = raw.index(b"end_header\n") + len(b"end_header\n")
        head = raw[:head_end].decode()
        nv = int(head.split("element vertex ")[1].split()[0])
        k = span_m / MESH_SPAN_M   # the 3D SCENE reads mesh vertices in metres
        verts = struct.unpack_from(f"<{3*nv}f", raw, head_end)
        scaled = struct.pack(f"<{3*nv}f", *(v * k for v in verts))
        out = raw[:head_end] + scaled + raw[head_end + 12*nv:]
    except Exception as e:  # fall back to primitives if the mesh is missing
        LOGGER.warning(f"scene-visuals: no X2 mesh ({e}); drawing primitives")
        out = None
    _MESH_CACHE[span_m] = out
    return out


def scenery() -> List[Transform]:
    """Static scenery around the route (visual only: the physics flies above it)."""
    out = []
    trees = [(-0.22, 0.22), (-0.3, -0.05), (-0.18, -0.3), (0.12, -0.33), (0.3, -0.36), (0.48, -0.3),
             (0.85, -0.28), (0.95, -0.02), (0.9, 0.22), (-0.28, 0.42), (0.2, 0.25), (0.72, 0.24)]
    for i, (x, y) in enumerate(trees):
        h = 0.07 + 0.03 * ((i * 37) % 5) / 4
        out.append(_part(f"tree{i}-trunk", [x, y, h/2], Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=6, length_mm=h*1000)), [0.42, 0.28, 0.16]))
        out.append(_part(f"tree{i}-crown", [x, y, h + 0.025], Geometry(center=Pose(o_z=1), sphere=Sphere(radius_mm=38 + 8*(i % 3))),
                         [0.16 + 0.04*(i % 3), 0.45 + 0.05*(i % 2), 0.2]))
    rocks = [(0.16, 0.1, 18), (0.78, 0.1, 14), (-0.1, 0.3, 16), (0.55, -0.18, 12)]
    for i, (x, y, r) in enumerate(rocks):
        out.append(_part(f"rock{i}", [x, y, r/2000], Geometry(center=Pose(o_z=1), sphere=Sphere(radius_mm=r)), [0.5, 0.5, 0.52]))
    # Field station by the home pad, a weather mast, and a sampling buoy in the water.
    out.append(_part("station", [-0.2, -0.17, 0.035], Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=120, y=80, z=70))), [0.86, 0.84, 0.78]))
    out.append(_part("station-roof", [-0.2, -0.17, 0.075], Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=130, y=90, z=10))), [0.55, 0.2, 0.15]))
    out.append(_part("h2-cylinder-rack", [-0.12, -0.12, 0.03], Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=12, length_mm=60)), [0.9, 0.9, 0.92]))
    out.append(_part("wind-mast", [0.05, -0.2, 0.12], Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=3, length_mm=240)), [0.75, 0.75, 0.78]))
    out.append(_part("wind-sock", [0.075, -0.2, 0.23], Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=8, length_mm=50)), [1.0, 0.45, 0.1], o=(1, 0, 0)))
    out.append(_part("buoy", [0.45, 0.42, 0.015], Geometry(center=Pose(o_z=1), sphere=Sphere(radius_mm=14)), [1.0, 0.85, 0.1]))
    G = lambda geom_kw: Geometry(center=Pose(o_z=1), **geom_kw)
    bx = lambda x, y, z: G({"box": RectangularPrism(dims_mm=Vector3(x=x, y=y, z=z))})
    # Pines: stacked crowns that narrow upwards.
    for i, (x, y) in enumerate([(-0.33, 0.12), (-0.05, -0.38), (0.66, -0.38), (1.0, 0.1), (-0.12, 0.45)]):
        out.append(_part(f"pine{i}-trunk", [x, y, 0.03], G({"capsule": Capsule(radius_mm=5, length_mm=60)}), [0.38, 0.25, 0.14]))
        for j, (z, r) in enumerate([(0.05, 30), (0.085, 23), (0.115, 15)]):
            out.append(_part(f"pine{i}-crown{j}", [x, y, z], G({"sphere": Sphere(radius_mm=r)}), [0.08, 0.32 + 0.03*j, 0.16]))
    # Grass patches and a gravel path from the station to the home pad.
    for i, (x, y, sx, sy) in enumerate([(-0.25, 0.3, 220, 140), (0.3, -0.25, 260, 120), (0.85, 0.15, 180, 200), (0.05, 0.22, 160, 90)]):
        out.append(_part(f"grass{i}", [x, y, 0.0015], bx(sx, sy, 3), [0.42, 0.58, 0.3], opacity=200))
    out.append(_part("path", [-0.13, -0.09, 0.0012], bx(150, 30, 2.4), [0.72, 0.68, 0.6], th=34.0))
    # Reeds along the near river bank (the water spans y 0.305-0.655).
    for i in range(14):
        x = -0.25 + i * 0.085 + 0.02 * ((i * 7) % 3)
        if 0.48 < x < 0.72:
            continue
        out.append(_part(f"reed{i}", [x, 0.312, 0.02], G({"capsule": Capsule(radius_mm=2, length_mm=40)}), [0.45, 0.55, 0.25]))
    # Ripples on the water.
    for i, (x, y) in enumerate([(0.1, 0.42), (0.35, 0.55), (0.62, 0.47), (0.85, 0.58), (-0.15, 0.52)]):
        out.append(_part(f"ripple{i}", [x, y, 0.0065], bx(90, 6, 1), [0.85, 0.95, 1.0], opacity=110, th=8.0*i))
    # Pad markings: an H on the home pad, a target ring on the sampling pad.
    for i, (x, y, sx, sy) in enumerate([(-0.04, 0, 14, 100), (0.04, 0, 14, 100), (0, 0, 80, 14)]):
        out.append(_part(f"pad-h{i}", [x, y, 0.0106], bx(sx, sy, 1), [0.95, 0.95, 0.95]))
    for i in range(16):
        a = 2 * math.pi * i / 16
        out.append(_part(f"target{i}", [0.6 + 0.085*math.cos(a), 0.085*math.sin(a), 0.0106], bx(30, 7, 1), [0.95, 0.95, 0.95],
                         th=math.degrees(a) + 90))
    out.append(_part("target-dot", [0.6, 0.0, 0.0106], bx(20, 20, 1), [1.0, 0.3, 0.2]))
    # Planned route ghost: climb, cruise to the sampling post, descend (the yellow trail is the flown path).
    cz = 0.33
    for name, (x, y, z), o, length in [("route-climb", (0.0, 0.0, (0.06 + cz)/2), (0, 0, 1), cz - 0.06),
                                       ("route-cruise", (0.3, 0.0, cz), (1, 0, 0), 0.6),
                                       ("route-descend", (0.6, 0.0, (0.06 + cz)/2), (0, 0, 1), cz - 0.06)]:
        out.append(_part(name, [x, y, z], G({"capsule": Capsule(radius_mm=1.5, length_mm=length*1000)}), [0.3, 0.6, 1.0], opacity=90, o=o))
    return out


def _rot(q, v):
    """Rotate vector v by unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    n = math.sqrt(w*w + x*x + y*y + z*z) or 1.0
    w, x, y, z = w/n, x/n, y/n, z/n
    tx, ty, tz = 2*(y*v[2] - z*v[1]), 2*(z*v[0] - x*v[2]), 2*(x*v[1] - y*v[0])
    return (v[0] + w*tx + (y*tz - z*ty), v[1] + w*ty + (z*tx - x*tz), v[2] + w*tz + (x*ty - y*tx))


def quad_parts(c, size, q=(1.0, 0.0, 0.0, 0.0), status=None, beacon_rgb=None, spin=None):
    """A detailed quadrotor centred at c (m), tilted by the flight attitude q (w, x, y, z).

    Body, fuel-cell pod, H2 tank, 4 arms, 4 motor pods with hubs, 4 rotor discs (3 crossed blades of
    translucent plate each, so they read as round), 2 landing skids, plus a ground shadow and a height line.
    Each part's offset and axis are rotated by q; boxes use theta 0 about their tilted z axis, which is
    exact for level flight and visually right for the small tilts here.
    """
    w = max(size[0], size[1])
    arm = 0.30 * w
    rr = 0.19 * w
    mm = lambda v: v * 1000
    tilt_steep = abs(q[0]) < 0.999

    def at(off):
        r = _rot(q, off) if tilt_steep else off
        return [c[0] + r[0], c[1] + r[1], c[2] + r[2]]

    def axis(a):
        r = _rot(q, a) if tilt_steep else a
        n = math.sqrt(sum(i*i for i in r)) or 1.0
        return (r[0]/n, r[1]/n, r[2]/n)

    up = axis((0, 0, 1))
    box = lambda x, y, z: Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=mm(x), y=mm(y), z=mm(z))))
    cap = lambda r, l: Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=mm(r), length_mm=mm(l)))
    sph = lambda r: Geometry(center=Pose(o_z=1), sphere=Sphere(radius_mm=mm(r)))
    mesh = _x2_mesh(w)
    body_rgb = [0.22, 0.24, 0.28] if status is None else ([0.15, 0.6, 0.3] if status else [0.85, 0.15, 0.12])
    if mesh:
        out = [
            _part("drone", at((0, 0, 0)), Geometry(center=Pose(o_z=1), mesh=Mesh(content_type="ply", mesh=mesh)), body_rgb, o=up),
            _part("drone-fuelcell", at((0, 0, .21*w)), box(.26*w, .13*w, .08*w), [0.13, 0.42, 0.92], o=up),
            _part("drone-fc-fins", at((0, 0, .26*w)), box(.22*w, .10*w, .015*w), [0.7, 0.72, 0.76], o=up),
            _part("drone-tank", at((0, 0, .32*w)), cap(.05*w, .36*w), [0.93, 0.93, 0.95], o=axis((1, 0, 0))),
            _part("drone-valve", at((.2*w, 0, .32*w)), sph(.02*w), [0.85, 0.2, 0.15]),
        ]
        k = w / MESH_SPAN_M
        for r, (rx, ry, rz) in enumerate(X2_ROTORS):
            for b in range(2):
                out.append(_part(f"drone-prop{r}-{b}", at((rx*k, ry*k, (rz + 0.012)*k)), box(0.27*k, 0.022*k, 0.004*k),
                                 [0.08, 0.08, 0.1], opacity=200 if spin is None else 150,
                                 o=up, th=((spin or 0.0) * (1 if r % 2 else -1) + 90*b) % 360))
    else:
        out = [_part("drone", at((0, 0, 0)), box(.28*w, .28*w, .10*w), body_rgb, o=up)]
    if status is not None or beacon_rgb is not None:
        out.append(_part("drone-status", at((0, 0, .45*w)), sph(.045*w), beacon_rgb or ([0.1, 0.9, 0.3] if status else [1.0, 0.1, 0.1])))
    # Ground shadow and height line: make altitude readable from any viewing angle.
    alt = max(c[2] - 0.012, 0.0)
    out.append(_part("drone-shadow", [c[0], c[1], 0.0115], box(.75*w, .75*w, .001), [0.05, 0.05, 0.06], opacity=90))
    if alt > 0.03:
        out.append(_part("drone-altitude", [c[0], c[1], 0.012 + alt/2], Geometry(center=Pose(o_z=1), capsule=Capsule(radius_mm=1.2, length_mm=mm(alt))),
                         [1.0, 1.0, 1.0], opacity=110))
    return out


class SceneVisuals(WorldStateStore, EasyResource):
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "h2-drone"), "scene-visuals")

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        r = super().new(config, dependencies)
        r.reconfigure(config, dependencies)
        return r

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        a = struct_to_dict(config.attributes)
        return [str(a.get("world", "sim-world"))], [str(a.get("test_service", "simjam-test"))]

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        a = struct_to_dict(config.attributes)
        self.world = dependencies[GenericComponent.get_resource_name(str(a.get("world", "sim-world")))]
        self.prop = str(a.get("drone_prop", "drone"))
        self.drone_size = [float(v) for v in a.get("drone_size", [0.15, 0.11, 0.07])]
        self.poll_s = float(a.get("poll_s", 0.1))
        self.update_mode = str(a.get("update_mode", "fieldmask"))
        props = a.get("props") or DEFAULT_PROPS
        self.static: Dict[bytes, Transform] = {}
        for p in props:
            t = _box(str(p["name"]), [float(v) for v in p["position"]], [float(v) for v in p["scale"]],
                     [float(v) for v in p.get("color", [0.6, 0.6, 0.6])])
            self.static[t.uuid] = t
        if a.get("scenery", True):
            for t in scenery():
                self.static[t.uuid] = t
        self.test = None
        test_name = str(a.get("test_service", "simjam-test"))
        for rn, dep in dependencies.items():
            if rn.name == test_name:
                self.test = dep
        self.status = None
        self._last_status = 0.0
        self.drone: Optional[Transform] = None
        self.trail: List[Transform] = []
        self._last_dot = None
        self._last_read = 0.0

    async def _read_drone(self) -> Transform:
        if self.drone is not None and time.monotonic() - self._last_read < self.poll_s * 0.5:
            return self.drone
        got = await self.world.do_command({"command": "get_prop_pose", "prop": self.prop})
        pos = [float(v) for v in got["pose"]["position"]]
        quat = [float(v) for v in got["pose"].get("orientation_wxyz", [1, 0, 0, 0])]
        airborne = pos[2] > 0.06
        if getattr(self, "test", None) is not None and not airborne and time.monotonic() - self._last_status > 1.0:
            self._last_status = time.monotonic()
            try:
                st = await self.test.do_command({"command": "status"})
                self.status = st.get("passed")
            except Exception:
                self.status = None
        if airborne:
            self.status = None   # a new flight: clear the last verdict
        beacon = [1.0, 0.75, 0.1] if airborne else None
        self._spin = ((getattr(self, "_spin", None) or 0.0) + 47.0) % 360 if airborne else None
        self.parts = quad_parts(pos, self.drone_size, tuple(quat), status=getattr(self, "status", None),
                                beacon_rgb=beacon, spin=self._spin)
        self.drone = self.parts[0]
        self._last_read = time.monotonic()
        self._update_trail(pos)
        return self.drone

    def _update_trail(self, pos):
        on_ground = pos[2] < 0.06 and math.hypot(pos[0], pos[1]) < 0.05
        if on_ground:
            self._grounded = True
            return
        if getattr(self, "_grounded", True):   # new takeoff: start a fresh trail
            self.trail, self._last_dot, self._grounded = [], None, False
        if self._last_dot is None or math.dist(pos, self._last_dot) >= TRAIL_STEP_M:
            i = len(self.trail) % TRAIL_MAX
            dot = _dot(f"trail-{i:02d}", pos, TRAIL_COLOR)
            if len(self.trail) < TRAIL_MAX:
                self.trail.append(dot)
            else:
                self.trail[i] = dot
            self._last_dot = pos

    def _all(self) -> Dict[bytes, Transform]:
        out = dict(self.static)
        for t in getattr(self, "parts", []):
            out[t.uuid] = t
        for t in self.trail:
            out[t.uuid] = t
        return out

    async def list_uuids(self, *, extra: Optional[Mapping[str, Any]] = None, timeout: Optional[float] = None,
                         **kwargs) -> List[bytes]:
        try:
            await self._read_drone()
        except Exception as e:  # world not ready yet: still draw the static scene
            LOGGER.warning(f"scene-visuals: can't read drone pose: {e}")
        return list(self._all().keys())

    async def get_transform(self, uuid: bytes, *, extra: Optional[Mapping[str, Any]] = None,
                            timeout: Optional[float] = None, **kwargs) -> Transform:
        if any(uuid == t.uuid for t in getattr(self, "parts", [])):
            await self._read_drone()
        t = self._all().get(uuid)
        if t is None:
            raise ValueError("unknown transform uuid")
        return t

    async def stream_transform_changes(self, *, extra: Optional[Mapping[str, Any]] = None,
                                       timeout: Optional[float] = None, **kwargs
                                       ) -> AsyncGenerator[StreamTransformChangesResponse, None]:
        sent: Dict[bytes, bytes] = {u: t.SerializeToString() for u, t in self._all().items()}
        while True:
            try:
                await self._read_drone()
            except Exception as e:
                LOGGER.warning(f"scene-visuals: can't read drone pose: {e}")
                await asyncio.sleep(1.0)
                continue
            now = self._all()
            for u, t in now.items():
                blob = t.SerializeToString()
                if u not in sent:
                    yield StreamTransformChangesResponse(change_type=TransformChangeType.TRANSFORM_CHANGE_TYPE_ADDED, transform=t)
                elif sent[u] != blob:
                    old_t = Transform.FromString(sent[u])
                    paths = [f for f in UPDATE_PATHS if getattr(old_t, f) != getattr(t, f)] or UPDATE_PATHS
                    if getattr(self, "update_mode", "fieldmask") == "readd":
                        yield StreamTransformChangesResponse(change_type=TransformChangeType.TRANSFORM_CHANGE_TYPE_REMOVED,
                                                             transform=Transform(uuid=u))
                        yield StreamTransformChangesResponse(change_type=TransformChangeType.TRANSFORM_CHANGE_TYPE_ADDED, transform=t)
                    else:
                        # An UPDATED change only applies the fields named in updated_fields.
                        yield StreamTransformChangesResponse(change_type=TransformChangeType.TRANSFORM_CHANGE_TYPE_UPDATED, transform=t,
                                                             updated_fields=FieldMask(paths=paths))
                sent[u] = blob
            for u in [u for u in sent if u not in now]:
                yield StreamTransformChangesResponse(change_type=TransformChangeType.TRANSFORM_CHANGE_TYPE_REMOVED,
                                                     transform=Transform(uuid=u))
                del sent[u]
            await asyncio.sleep(self.poll_s)

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None,
                         **kwargs) -> Mapping[str, ValueTypes]:
        if command.get("command") == "clear_trail":
            self.trail, self._last_dot = [], None
            return {"cleared": True}
        return {"transforms": len(self._all())}

import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from tools.native_flight.isaac_backend import IsaacBackend, world_vector_in_body


def test_physx_world_velocity_and_drag_are_in_the_same_body_axes():
    half = math.sqrt(0.5)
    q = (half, 0.0, 0.0, half)  # body +X points along world +Y
    sim = IsaacBackend.__new__(IsaacBackend)
    sim.profile = SimpleNamespace(arm_offset_m=0.2, mission_distance_m=300.0)
    sim.mass_kg, sim.rest_z, sim._tick, sim._poses = 3.0, 0.045, 0, None
    sim.pose = lambda: ((12.0, 0.0, 6.045), q)
    sim.contact = lambda: False
    sim.body, sim.world = Mock(), Mock()
    sim.body.get_velocities.return_value = np.asarray([[0.0, 5.0, 0.0, 0.0, 2.0, 0.0]])
    state = sim.state()
    assert state.orientation_wxyz == q
    assert state.angular_velocity_body_rad_s == pytest.approx((2.0, 0.0, 0.0))
    assert (state.x_m, state.z_m, state.vy_m_s) == pytest.approx((12.0, 6.0, 5.0))
    sim.step_with_drag((9.0, 7.0, 7.0, 7.0), 3.0, (0.0, -3.0, 0.0))
    args = sim.body.apply_forces_and_torques_at_pos.call_args.kwargs
    np.testing.assert_allclose(args['forces'][0], (-3.0, 0.0, 30.0), atol=1e-8)
    np.testing.assert_allclose(args['torques'][0], (0.4, -0.4, 0.0))
    assert args['is_global'] is False
    sim.world.step.assert_called_once_with(render=False)


def test_world_gravity_vector_when_body_pitches_ninety_degrees():
    half = math.sqrt(0.5)
    assert world_vector_in_body((half, 0, half, 0), (0, 0, -1)) == pytest.approx((1, 0, 0))

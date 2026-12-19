"""Check numerical model, RC sign conventions and footprint collisions."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from usv_navigation.virtual_boat import VirtualBoat, hull_hits_box, pwm_to_thrust


@pytest.fixture
def parameters():
    root = Path(__file__).resolve().parents[3]
    config = root / 'USV_MCP/usv_mpc_ws/src/usv_bringup/config'
    vehicle = yaml.safe_load((config / 'usv_params_B.yaml').read_text())[
        '/**']['ros__parameters']['vehicle']
    control = yaml.safe_load((config / 'mpc_params_B.yaml').read_text())[
        '/**']['ros__parameters']
    return vehicle, control


def test_rest_equilibrium_and_straight_acceleration(parameters):
    vehicle, _ = parameters
    boat = VirtualBoat(vehicle)
    boat.advance([0.0, 0.0], 0.05)
    assert np.array_equal(boat.state, np.zeros(6))
    derivative = boat.derivative(np.zeros(6), [10.0, 10.0])
    assert derivative[3] == pytest.approx(20.0 / (vehicle['mass'] - vehicle['Xu_dot']))
    for _ in range(40):
        boat.advance([10.0, 10.0], 0.05)
    assert boat.state[0] > 0.5
    assert np.allclose(boat.state[[1, 2, 4, 5]], 0.0)


def test_pwm_inverse_preserves_steering_sign_and_release(parameters):
    _, control = parameters
    channels = [0] * 18
    channels[0], channels[2] = 1500, 1900
    assert np.allclose(pwm_to_thrust(channels, control), [25.0, 25.0])
    channels[0], channels[2] = 1400, 1500
    assert np.allclose(pwm_to_thrust(channels, control), [-6.25, 6.25])
    channels[2] = 0
    assert np.allclose(pwm_to_thrust(channels, control), 0.0)


def test_rotated_hull_is_checked_not_just_its_center():
    hull = [[-1.0, -0.3], [1.0, -0.3], [1.0, 0.3], [-1.0, 0.3]]
    box = (0.8, 1.2, -0.2, 0.2)
    assert hull_hits_box([0.0, 0.0, 0.0], hull, box)
    assert not hull_hits_box([0.0, 0.0, np.pi / 2], hull, box)


def test_unbounded_step_and_invalid_forces_are_rejected(parameters):
    boat = VirtualBoat(parameters[0])
    with pytest.raises(ValueError):
        boat.advance([0.0, 0.0], 10.0)
    with pytest.raises(ValueError):
        boat.advance([float('nan'), 0.0], 0.05)

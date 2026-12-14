"""Numerical bench model matching the MPC's six-state Fossen equations.

This is a matched-model software test, not an independent validation of the
boat's hydrodynamic parameters or real ArduPilot/ESC actuation.
"""

import math

import numpy as np


class VirtualBoat:
    """Integrate [x, y, yaw, surge, sway, yaw_rate] using RK4."""

    def __init__(self, vehicle):
        self.p = vehicle
        self.state = np.zeros(6)
        p = self.p
        self.m11 = p['mass'] - p['Xu_dot']
        self.m22 = p['mass'] - p['Yv_dot']
        self.m23 = p['mass'] * p['xg'] - p['Yr_dot']
        mass = [[self.m11, 0.0, 0.0],
                [0.0, self.m22, self.m23],
                [0.0, p['mass'] * p['xg'] - p['Nv_dot'], p['Iz'] - p['Nr_dot']]]
        self.inverse_mass = np.linalg.inv(mass)

    def derivative(self, state, thrust):
        """Evaluate the same continuous model used by usv_mpc_cpp."""
        p = self.p
        _, _, yaw, u, v, r = state
        c13 = -self.m22 * v - self.m23 * r
        c23 = self.m11 * u
        coriolis = np.array([[0.0, 0.0, c13], [0.0, 0.0, c23],
                             [-c13, -c23, 0.0]])
        damping = np.array([
            [-p['Xu'] - p['Xuu'] * abs(u), 0.0, 0.0],
            [0.0, -p['Yv'] - p['Yvv'] * abs(v), -p['Yr'] - p['Yrr'] * abs(r)],
            [0.0, -p['Nv'] - p['Nvv'] * abs(v), -p['Nr'] - p['Nrr'] * abs(r)],
        ])
        tau = np.array([thrust[0] + thrust[1], 0.0,
                        p['d_thruster'] * (thrust[1] - thrust[0])])
        velocity = np.array([u, v, r])
        acceleration = self.inverse_mass @ (tau - (coriolis + damping) @ velocity)
        return np.array([math.cos(yaw) * u - math.sin(yaw) * v,
                         math.sin(yaw) * u + math.cos(yaw) * v, r, *acceleration])

    def advance(self, thrust, dt):
        """Integrate a bounded duration, including all four RK4 stages."""
        if not 0.0 <= dt <= 0.1 or not np.isfinite(thrust).all():
            raise ValueError('invalid virtual-model time step or thrust')
        state = self.state
        k1 = self.derivative(state, thrust)
        k2 = self.derivative(state + 0.5 * dt * k1, thrust)
        k3 = self.derivative(state + 0.5 * dt * k2, thrust)
        k4 = self.derivative(state + dt * k3, thrust)
        self.state = state + dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6.0
        self.state[2] = math.atan2(math.sin(self.state[2]), math.cos(self.state[2]))
        if not np.isfinite(self.state).all():
            raise ValueError('virtual model diverged')


def pwm_to_thrust(channels, config):
    """Invert the controller's linearized RC mixer, including its sign settings."""
    steering = channels[config['rc_steering_channel']]
    throttle = channels[config['rc_throttle_channel']]
    if steering in (0, 65535) or throttle in (0, 65535):
        return np.zeros(2)
    center = config['rc_pwm_center']

    def axis(value):
        value = min(config['rc_pwm_max'], max(config['rc_pwm_min'], value))
        scale = (config['rc_pwm_max'] - center if value >= center
                 else center - config['rc_pwm_min'])
        return (value - center) / scale

    throttle_axis = config['throttle_sign'] * axis(throttle)
    steering_axis = config['steering_sign'] * axis(steering)
    maximum = config['dynamic']['T_max']
    minimum = config['dynamic']['T_min']
    surge = throttle_axis * (maximum if throttle_axis >= 0 else -minimum)
    differential = steering_axis * max(maximum, -minimum)
    return np.clip([surge - differential, surge + differential], minimum, maximum)


def hull_hits_box(state, hull, box):
    """Check the oriented hull against an axis-aligned rectangle using SAT."""
    x, y, yaw = state[:3]
    rot = np.array([[math.cos(yaw), -math.sin(yaw)],
                    [math.sin(yaw), math.cos(yaw)]])
    polygon = np.asarray(hull) @ rot.T + [x, y]
    xmin, xmax, ymin, ymax = box
    rectangle = np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]])
    for axis in (np.array([1.0, 0.0]), np.array([0.0, 1.0]), rot[:, 0], rot[:, 1]):
        a, b = polygon @ axis, rectangle @ axis
        if a.max() < b.min() or b.max() < a.min():
            return False
    return True

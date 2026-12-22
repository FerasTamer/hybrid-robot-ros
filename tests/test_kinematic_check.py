"""Checks of the waypoint controller's control law, run without ROS (pytest)."""

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import kinematic_check as kc


def test_shipped_gains_satisfy_stability_conditions():
    margins = kc.stability_margins(**kc.GAINS)
    assert all(m > 0 for m in margins.values()), margins


def test_wrap_angle_maps_into_minus_pi_pi():
    ctrl = kc.make_controller()
    for angle in (0.0, math.pi / 2, 3 * math.pi, -3 * math.pi, 7.0, -7.0):
        wrapped = ctrl.wrap_angle(angle)
        assert -math.pi <= wrapped <= math.pi
        assert math.isclose(math.sin(wrapped), math.sin(angle), abs_tol=1e-12)
        assert math.isclose(math.cos(wrapped), math.cos(angle), abs_tol=1e-12)


def test_commands_respect_velocity_limits():
    ctrl = kc.make_controller()
    rng = random.Random(1)
    for _ in range(500):
        ctrl.x, ctrl.y, ctrl.yaw = rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi)
        v, w, _ = ctrl.compute_control(rng.uniform(-5, 5), rng.uniform(-5, 5))
        assert abs(v) <= kc.LIMITS["max_linear"] + 1e-12
        assert abs(w) <= kc.LIMITS["max_angular"] + 1e-12


def test_square_route_is_completed():
    run = kc.simulate(kc.make_controller())
    assert run.finished
    assert run.arrivals_s == sorted(run.arrivals_s)


def test_route_is_completed_from_random_start_poses():
    rng = random.Random(0)
    for _ in range(50):
        start = (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi))
        assert kc.simulate(kc.make_controller(), start=start).finished, start


def test_heading_term_lengthens_the_route():
    """k_beta steers toward heading 0 at every waypoint, which is a detour on a square route."""
    shipped = kc.simulate(kc.make_controller())
    no_heading = kc.simulate(kc.make_controller({"k_beta": 0.0}))
    assert kc.path_length(shipped) > kc.path_length(no_heading)
    assert kc.max_excursion(shipped) > kc.max_excursion(no_heading)

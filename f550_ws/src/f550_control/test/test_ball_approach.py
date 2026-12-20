"""Tests for the pure vision-guided velocity planner."""

import math

import pytest

from f550_control.ball_approach import (
    ALIGN_DESCEND,
    ball_offset_ned,
    Camera,
    estimate_height,
    GOTO_DROP,
    HeightEstimator,
    LANDING,
    limit_speed,
    MAX_SPEED,
    Observation,
    pick_target,
    PickupPlanner,
    PlannerConfig,
    SEARCH,
    slew_vector,
    TAKEOFF,
)

# Intrinsics of the PX4 ``mono_cam`` model: 1280x960, 1.74 rad horizontal FOV.
CAMERA = Camera.from_fov(1280, 960, 1.74)
BALL_DIAMETER = 0.066  # m, the world uses radius 0.033


def observe(track_id, north, east, height, heading=0.0):
    """Project a ball at (north, east) from the vehicle into the image."""
    forward = north * math.cos(heading) + east * math.sin(heading)
    right = -north * math.sin(heading) + east * math.cos(heading)
    return Observation(
        track_id,
        CAMERA.cx + right * CAMERA.fx / height,
        CAMERA.cy - forward * CAMERA.fy / height,
        CAMERA.fx * BALL_DIAMETER / height)


def test_height_from_diameter_is_inverse_pinhole():
    for height in (0.4, 1.0, 2.5):
        diameter = CAMERA.fx * BALL_DIAMETER / height
        assert estimate_height(
            diameter, CAMERA.fx, BALL_DIAMETER) == pytest.approx(height)


def test_height_rejects_tiny_or_invalid_boxes():
    assert estimate_height(2.0, CAMERA.fx, BALL_DIAMETER) is None
    assert estimate_height(float('nan'), CAMERA.fx, BALL_DIAMETER) is None
    assert estimate_height(20.0, 0.0, BALL_DIAMETER) is None


def test_offset_forward_and_right_at_zero_heading():
    height = 1.0
    ahead = observe('a', 0.5, 0.0, height)
    assert ahead.v < CAMERA.cy  # forward is up in the image
    north, east = ball_offset_ned(ahead, CAMERA, height, 0.0)
    assert (north, east) == pytest.approx((0.5, 0.0))

    right = observe('b', 0.0, 0.5, height)
    north, east = ball_offset_ned(right, CAMERA, height, 0.0)
    assert (north, east) == pytest.approx((0.0, 0.5))


def test_offset_rotates_with_heading():
    heading = math.radians(90)  # nose pointing east
    obs = observe('a', 0.0, 0.7, 1.0, heading)
    assert obs.v < CAMERA.cy  # east is straight ahead when facing east
    north, east = ball_offset_ned(obs, CAMERA, 1.0, heading)
    assert (north, east) == pytest.approx((0.0, 0.7))


def test_pick_target_prefers_closest_to_image_centre():
    near = observe('near', 0.2, 0.1, 1.5)
    far = observe('far', 1.5, -1.0, 1.5)
    assert pick_target([far, near], CAMERA).track_id == 'near'
    assert pick_target([], CAMERA) is None


def test_locked_target_is_sticky_and_strict():
    near = observe('near', 0.2, 0.1, 1.5)
    far = observe('far', 1.5, -1.0, 1.5)
    assert pick_target([near, far], CAMERA, 'far').track_id == 'far'
    assert pick_target([near], CAMERA, 'far') is None


def test_limit_speed_caps_the_vector_norm():
    limited = limit_speed((1.0, 1.0, 1.0))
    assert math.sqrt(sum(c * c for c in limited)) == pytest.approx(MAX_SPEED)
    assert limit_speed((0.05, 0.0, 0.0)) == (0.05, 0.0, 0.0)


def test_slew_vector_limits_the_change_per_step():
    result = slew_vector((0.0, 0.0, 0.0), (0.2, 0.0, 0.0), 0.04)
    assert result == pytest.approx((0.04, 0.0, 0.0))
    assert slew_vector((0.0, 0.0, 0.0), (0.01, 0.0, 0.0), 0.04) == (
        0.01, 0.0, 0.0)


def test_height_estimator_blends_and_rejects_isolated_outliers():
    estimator = HeightEstimator(1.0, gain=0.5)
    estimator.update(1.2)
    assert estimator.value == pytest.approx(1.1)
    estimator.update(5.0)  # single outlier is ignored
    assert estimator.value == pytest.approx(1.1)
    estimator.predict(0.2, 1.0)
    assert estimator.value == pytest.approx(1.3)


def test_height_estimator_accepts_persistent_change():
    estimator = HeightEstimator(1.0, accept_after=3)
    for _ in range(3):
        estimator.update(3.0)
    assert estimator.value == pytest.approx(3.0)


def test_config_never_exceeds_the_speed_limit():
    config = PlannerConfig(max_speed=1.5, climb_speed=1.0, descend_speed=1.0)
    assert config.max_speed == MAX_SPEED
    assert config.climb_speed <= MAX_SPEED
    assert config.descend_speed <= MAX_SPEED


def test_config_rejects_inverted_hysteresis():
    with pytest.raises(ValueError):
        PlannerConfig(align_tolerance=0.2, align_release=0.1)


class ToyVehicle:
    """Kinematic vehicle that follows the commanded velocity with lag."""

    def __init__(self, height):
        self.pos = [0.0, 0.0]
        self.height = height
        self.vel = [0.0, 0.0, 0.0]  # north, east, up

    def step(self, command, dt, lag=0.3):
        wanted = (command.vn, command.ve, -command.vd)
        for axis in range(3):
            self.vel[axis] += (wanted[axis] - self.vel[axis]) * dt / lag
        self.pos[0] += self.vel[0] * dt
        self.pos[1] += self.vel[1] * dt
        self.height += self.vel[2] * dt


def run_mission(balls, heading=0.0, seconds=400.0, true_ground=0.2,
                initial_height=None, stop_at=None):
    """Closed-loop run; returns (planner, vehicle, max_speed, trace)."""
    dt = 0.1
    config = PlannerConfig()
    planner = PickupPlanner(
        config, CAMERA, BALL_DIAMETER, drop_ned=(0.0, -4.0))
    vehicle = ToyVehicle(true_ground)
    planner.reset(
        true_ground if initial_height is None else initial_height, 0.0)
    peak = 0.0
    trace = []
    now = 0.0
    while now < seconds:
        now += dt
        if round(now / dt) % 2 == 0:  # detector at 5 Hz
            visible = []
            for track_id, (north, east) in balls.items():
                obs = observe(track_id, north - vehicle.pos[0],
                              east - vehicle.pos[1], vehicle.height, heading)
                inside = (0 <= obs.u <= 1280 and 0 <= obs.v <= 960)
                if inside and planner.state in (TAKEOFF, SEARCH,
                                                ALIGN_DESCEND):
                    visible.append(obs)
            planner.on_detections(visible, now, heading, vehicle.pos)
        command = planner.update(dt, now, vehicle.pos)
        vehicle.step(command, dt)
        peak = max(peak, math.sqrt(sum(v * v for v in vehicle.vel)),
                   command.speed())
        trace.append((now, planner.state))
        if stop_at is not None and planner.state == stop_at:
            break
    return planner, vehicle, peak, trace


def test_takeoff_reaches_search_height_blind_with_dead_reckoning():
    planner, vehicle, peak, _ = run_mission({}, seconds=30.0)
    assert planner.state == SEARCH
    assert vehicle.height == pytest.approx(1.5, abs=0.25)
    assert peak <= MAX_SPEED + 1e-6


def test_approach_centres_on_the_nearest_ball_before_descending():
    balls = {'ball_1': (0.6, 0.4), 'ball_2': (2.0, -1.0)}
    planner, vehicle, peak, trace = run_mission(
        balls, seconds=300.0, stop_at='GRAB')
    assert planner.state == 'GRAB'
    assert planner.locked_id == 'ball_1'
    assert math.hypot(vehicle.pos[0] - 0.6, vehicle.pos[1] - 0.4) < 0.10
    assert vehicle.height <= 0.45
    assert peak <= MAX_SPEED + 1e-6


def test_no_descent_while_misaligned():
    balls = {'ball_1': (0.8, 0.0)}
    planner, vehicle, _, trace = run_mission(
        balls, seconds=300.0, stop_at='ALIGN_DESCEND')
    assert planner.state == 'ALIGN_DESCEND'
    assert vehicle.height >= 1.3  # still near the search height


def test_works_with_a_rotated_vehicle():
    balls = {'ball_1': (-0.5, 0.7)}
    planner, vehicle, peak, _ = run_mission(
        balls, heading=math.radians(135), seconds=300.0, stop_at='GRAB')
    assert planner.state == 'GRAB'
    assert math.hypot(vehicle.pos[0] + 0.5, vehicle.pos[1] - 0.7) < 0.10
    assert peak <= MAX_SPEED + 1e-6


def test_full_mission_returns_home_and_requests_landing():
    balls = {'ball_1': (0.5, 0.3)}
    planner, vehicle, peak, trace = run_mission(
        balls, seconds=1500.0, stop_at=LANDING)
    states = [state for _, state in trace]
    assert planner.state == LANDING
    assert GOTO_DROP in states and 'DROP' in states and 'RTL' in states
    assert math.hypot(*vehicle.pos) < 0.4
    assert peak <= MAX_SPEED + 1e-6


def test_vision_corrects_a_wrong_initial_height_estimate():
    balls = {'ball_1': (0.0, 0.0)}
    planner, vehicle, _, _ = run_mission(
        balls, seconds=20.0, initial_height=0.8, true_ground=1.5)
    assert planner.height.value == pytest.approx(vehicle.height, abs=0.15)


def test_lost_ball_returns_to_search():
    config = PlannerConfig()
    planner = PickupPlanner(config, CAMERA, BALL_DIAMETER, (0.0, 0.0))
    planner.reset(1.5, 0.0)
    now = 0.0
    planner.state = SEARCH
    planner.on_detections([observe('a', 0.0, 0.0, 1.5)], now, 0.0, (0, 0))
    planner.update(0.1, now, (0.0, 0.0))
    assert planner.state == ALIGN_DESCEND
    for _ in range(40):  # four seconds without detections
        now += 0.1
        planner.update(0.1, now, (0.0, 0.0))
    assert planner.state == SEARCH
    assert planner.locked_id is None

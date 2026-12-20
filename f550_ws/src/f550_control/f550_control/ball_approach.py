"""
Vision-guided, velocity-controlled ball pickup logic (no ROS dependency).

The planner never commands a position.  Every cycle it returns a NED velocity
that is clamped to ``MAX_SPEED`` (20 cm/s, as a 3D vector norm) and rate
limited.  Height is not taken from a PX4 reference: it is estimated from the
apparent size of a ball (known real diameter) in the downward camera, and
dead-reckoned from the commanded vertical velocity whenever no ball is seen.

Each detected ball is tracked in world NED coordinates by its own 2D Extended
Kalman Filter (EKF) with a nonlinear pinhole pixel measurement model.  Once
locked onto a ball, new balls are stored in separate memory entries without
replacing the locked target.

Frames
------
* Image: ``u`` to the right, ``v`` down, in pixels.  The camera looks down with
  the top of the image pointing to the nose of the vehicle (verified against
  the ``mono_cam`` pose in the SDF; flip with the sign arguments if a model
  differs).
* NED: north, east, down.  ``heading`` is the yaw from north, clockwise.
* Heights are positive up, in metres, measured from the camera to the ball.
"""

from dataclasses import dataclass
import math

# Hard cap required by the project: never command more than 20 cm/s.
MAX_SPEED = 0.20

# Smallest bounding box (pixels) that still gives a trustworthy distance.
MIN_DIAMETER_PX = 4.0

TAKEOFF = 'TAKEOFF'
SEARCH = 'SEARCH'
ALIGN_DESCEND = 'ALIGN_DESCEND'
GRAB_LAND = 'GRAB_LAND'
WAIT_TAKEOFF = 'WAIT_TAKEOFF'
GRAB = GRAB_LAND
GOTO_DROP = 'GOTO_DROP'
DESCEND_DROP = 'DESCEND_DROP'
DROP = 'DROP'
RTL = 'RTL'
LANDING = 'LANDING'
COMPLETE = 'COMPLETE'

# States in which a camera ball is the object being approached, so its size
# may correct the height estimate.  After the grab a ball sits under the
# camera at a fixed distance and would corrupt the estimate.
VISION_STATES = (TAKEOFF, SEARCH, ALIGN_DESCEND)


@dataclass(frozen=True)
class Camera:
    """Pinhole intrinsics of the downward camera, in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fov(cls, width, height, horizontal_fov):
        """Build square-pixel intrinsics from the image size and FOV (rad)."""
        focal = (width / 2.0) / math.tan(horizontal_fov / 2.0)
        return cls(focal, focal, width / 2.0, height / 2.0)


@dataclass(frozen=True)
class Observation:
    """One detected ball: box centre and mean box size, in pixels."""

    track_id: str
    u: float
    v: float
    diameter_px: float


class BallPositionEKF:
    """2D NED world-position EKF with downward pinhole pixel measurements."""

    def __init__(self, north, east, init_std=0.6, process_var=0.002,
                 pixel_std=22.0, max_updates=20):
        """Initialise state and diagonal covariance around ``(north, east)``."""
        self.north = float(north)
        self.east = float(east)
        v0 = float(init_std) ** 2
        self.p00 = v0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = v0
        self.process_var = float(process_var)
        self.pixel_std = float(pixel_std)
        self.max_updates = int(max_updates)
        self.updates = 1
        self.frozen = self.max_updates > 0 and self.updates >= self.max_updates

    def predict(self, dt):
        """Inflate covariance slightly over elapsed time ``dt``."""
        if self.frozen or dt <= 0.0:
            return
        q = self.process_var * dt
        self.p00 += q
        self.p11 += q

    def _measurement_model(self, camera, height, heading, pos_ned,
                           right_sign=1.0, forward_sign=1.0):
        """Return predicted pixel ``(u_hat, v_hat)`` and 2x2 Jacobian H."""
        h = max(float(height), 0.15)
        dn = self.north - pos_ned[0]
        de = self.east - pos_ned[1]
        c = math.cos(heading)
        s = math.sin(heading)
        fwd = dn * c + de * s
        right = -dn * s + de * c
        u_hat = camera.cx + right_sign * (camera.fx / h) * right
        v_hat = camera.cy - forward_sign * (camera.fy / h) * fwd
        h00 = -right_sign * (camera.fx / h) * s
        h01 = right_sign * (camera.fx / h) * c
        h10 = -forward_sign * (camera.fy / h) * c
        h11 = -forward_sign * (camera.fy / h) * s
        return u_hat, v_hat, (h00, h01, h10, h11)

    def _innovation(self, obs, camera, height, heading, pos_ned,
                    right_sign=1.0, forward_sign=1.0):
        """Compute innovation vector, Jacobian H, R variance and inverse S."""
        u_hat, v_hat, jac = self._measurement_model(
            camera, height, heading, pos_ned, right_sign, forward_sign)
        h00, h01, h10, h11 = jac
        yu = obs.u - u_hat
        yv = obs.v - v_hat
        r_px = math.hypot(obs.u - camera.cx, obs.v - camera.cy)
        r_var = self.pixel_std ** 2 + (0.12 * r_px) ** 2

        hp00 = h00 * self.p00 + h01 * self.p10
        hp01 = h00 * self.p01 + h01 * self.p11
        hp10 = h10 * self.p00 + h11 * self.p10
        hp11 = h10 * self.p01 + h11 * self.p11

        s00 = hp00 * h00 + hp01 * h01 + r_var
        s01 = hp00 * h10 + hp01 * h11
        s11 = hp10 * h10 + hp11 * h11 + r_var
        det = s00 * s11 - s01 * s01
        if det <= 1e-12:
            return None
        inv_s = (s11 / det, -s01 / det, s00 / det)
        return yu, yv, jac, r_var, inv_s

    def mahalanobis_sq(self, obs, camera, height, heading, pos_ned,
                       right_sign=1.0, forward_sign=1.0):
        """Return squared Mahalanobis distance of ``obs`` to this ball."""
        res = self._innovation(
            obs, camera, height, heading, pos_ned, right_sign, forward_sign)
        if res is None:
            return float('inf')
        yu, yv, _, _, (inv00, inv01, inv11) = res
        return yu * (inv00 * yu + inv01 * yv) + yv * (inv01 * yu + inv11 * yv)

    def update(self, obs, camera, height, heading, pos_ned,
               right_sign=1.0, forward_sign=1.0):
        """Fuse one pixel observation with Joseph-form covariance update."""
        if self.frozen:
            return
        res = self._innovation(
            obs, camera, height, heading, pos_ned, right_sign, forward_sign)
        if res is None:
            return
        yu, yv, (h00, h01, h10, h11), r_var, (inv00, inv01, inv11) = res

        ph00 = self.p00 * h00 + self.p01 * h01
        ph01 = self.p00 * h10 + self.p01 * h11
        ph10 = self.p10 * h00 + self.p11 * h01
        ph11 = self.p10 * h10 + self.p11 * h11

        k00 = ph00 * inv00 + ph01 * inv01
        k01 = ph00 * inv01 + ph01 * inv11
        k10 = ph10 * inv00 + ph11 * inv01
        k11 = ph10 * inv01 + ph11 * inv11

        self.north += k00 * yu + k01 * yv
        self.east += k10 * yu + k11 * yv

        i00 = 1.0 - (k00 * h00 + k01 * h10)
        i01 = -(k00 * h01 + k01 * h11)
        i10 = -(k10 * h00 + k11 * h10)
        i11 = 1.0 - (k10 * h01 + k11 * h11)

        ip00 = i00 * self.p00 + i01 * self.p10
        ip01 = i00 * self.p01 + i01 * self.p11
        ip10 = i10 * self.p00 + i11 * self.p10
        ip11 = i10 * self.p01 + i11 * self.p11

        np00 = ip00 * i00 + ip01 * i01 + (k00 * k00 + k01 * k01) * r_var
        np01 = ip00 * i10 + ip01 * i11 + (k00 * k10 + k01 * k11) * r_var
        np10 = ip10 * i00 + ip11 * i01 + (k10 * k00 + k11 * k01) * r_var
        np11 = ip10 * i10 + ip11 * i11 + (k10 * k10 + k11 * k11) * r_var
        sym = 0.5 * (np01 + np10)
        self.p00 = max(np00, 1e-5)
        self.p01 = sym
        self.p10 = sym
        self.p11 = max(np11, 1e-5)
        self.updates += 1
        if self.max_updates > 0 and self.updates >= self.max_updates:
            self.frozen = True


@dataclass
class RememberedBall:
    """
    Persistent world-frame (NED) EKF record of a detected ball.

    Entries are never deleted on timeout or target switch; they are removed
    only once the ball is collected after grab landing.
    """

    memory_id: str
    track_id: str
    ekf: BallPositionEKF
    last_seen: float
    defer_until: float = 0.0

    @property
    def world_n(self):
        """Return EKF-estimated north position in NED metres."""
        return self.ekf.north

    @property
    def world_e(self):
        """Return EKF-estimated east position in NED metres."""
        return self.ekf.east


@dataclass(frozen=True)
class Command:
    """Velocity setpoint in NED (m/s); ``vd`` is positive downwards."""

    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0

    def speed(self):
        """Return the 3D speed magnitude."""
        return math.sqrt(self.vn ** 2 + self.ve ** 2 + self.vd ** 2)


def estimate_height(diameter_px, fx, ball_diameter):
    """
    Return the camera-to-ball distance in metres, or ``None`` if unusable.

    Pinhole model: ``diameter_px = fx * ball_diameter / height``.
    """
    if (not math.isfinite(diameter_px) or diameter_px < MIN_DIAMETER_PX
            or fx <= 0.0 or ball_diameter <= 0.0):
        return None
    return fx * ball_diameter / diameter_px


def ball_offset_ned(observation, camera, height, heading,
                    right_sign=1.0, forward_sign=1.0):
    """Return the ball position relative to the vehicle as (north, east) m."""
    right = right_sign * (observation.u - camera.cx) * height / camera.fx
    forward = forward_sign * (camera.cy - observation.v) * height / camera.fy
    north = forward * math.cos(heading) - right * math.sin(heading)
    east = forward * math.sin(heading) + right * math.cos(heading)
    return north, east


def pick_target(observations, camera, locked_id=None):
    """
    Choose the ball to approach.

    With ``locked_id`` the same track is kept, and ``None`` is returned if it
    is not visible (so the planner can time it out instead of jumping to
    another ball).  Without a lock the ball closest to the image centre, i.e.
    the closest one to the vehicle, is chosen.
    """
    if locked_id is not None:
        for observation in observations:
            if observation.track_id == locked_id:
                return observation
        return None
    if not observations:
        return None
    return min(
        observations,
        key=lambda o: math.hypot(o.u - camera.cx, o.v - camera.cy))


def limit_speed(vector, max_speed=MAX_SPEED):
    """Scale ``vector`` down so its norm does not exceed ``max_speed``."""
    norm = math.sqrt(sum(component ** 2 for component in vector))
    if norm <= max_speed or norm == 0.0:
        return tuple(vector)
    scale = max_speed / norm
    return tuple(component * scale for component in vector)


def slew_vector(previous, target, max_step):
    """Move ``previous`` toward ``target`` by at most ``max_step`` (norm)."""
    delta = tuple(t - p for p, t in zip(previous, target))
    norm = math.sqrt(sum(component ** 2 for component in delta))
    if norm <= max_step or norm == 0.0:
        return tuple(target)
    scale = max_step / norm
    return tuple(p + d * scale for p, d in zip(previous, delta))


def clamp(value, low, high):
    """Return ``value`` limited to ``[low, high]``."""
    return max(low, min(high, value))


class HeightEstimator:
    """Blend ball-size measurements with dead reckoning of the climb rate."""

    def __init__(self, initial=0.0, gain=0.3, accept_after=3):
        """Start at ``initial`` m; ``gain`` weights each new measurement."""
        self.value = float(initial)
        self.gain = gain
        self.accept_after = accept_after
        self._rejected = 0

    def reset(self, value):
        """Restart the estimate at ``value`` metres."""
        self.value = float(value)
        self._rejected = 0

    def predict(self, climb_rate, dt):
        """Integrate the commanded climb rate (m/s, positive up)."""
        self.value += climb_rate * dt

    def update(self, measurement):
        """Blend one vision measurement, ignoring isolated outliers."""
        allowed_jump = max(0.3, 0.5 * self.value)
        if abs(measurement - self.value) > allowed_jump:
            self._rejected += 1
            if self._rejected < self.accept_after:
                return
            self.value = measurement
        else:
            self.value += self.gain * (measurement - self.value)
        self._rejected = 0


@dataclass
class PlannerConfig:
    """Tunable mission parameters (metres, seconds, m/s)."""

    max_speed: float = MAX_SPEED
    search_height: float = 3.0
    grab_height: float = 0.5
    transit_height: float = 2.0
    drop_height: float = 1.2
    kp_xy: float = 0.8
    kp_z: float = 0.6
    climb_speed: float = 0.20
    descend_speed: float = 0.15
    align_tolerance: float = 0.05
    align_release: float = 0.12
    align_tolerance_high: float = 0.35
    align_release_high: float = 0.55
    align_high_height: float = 2.0
    align_low_height: float = 1.0
    height_tolerance: float = 0.10
    xy_tolerance: float = 0.30
    transit_gate: float = 0.30
    lost_timeout: float = 20.0
    lost_speed_scale: float = 0.5
    obs_timeout: float = 0.6
    pause: float = 5.0
    max_accel: float = 0.4
    height_gain: float = 0.3
    ground_height: float = 0.2
    ekf_process_var: float = 0.002
    ekf_pixel_std: float = 22.0
    ekf_gate_chi2: float = 16.0
    ekf_max_updates: int = 20
    memory_merge_radius: float = 0.55
    memory_defer_sec: float = 5.0
    continue_from_memory: bool = True

    def __post_init__(self):
        """Enforce the 20 cm/s ceiling whatever the caller passes."""
        self.max_speed = clamp(self.max_speed, 0.0, MAX_SPEED)
        self.climb_speed = min(self.climb_speed, self.max_speed)
        self.descend_speed = min(self.descend_speed, self.max_speed)
        self.lost_speed_scale = clamp(self.lost_speed_scale, 0.1, 1.0)
        if self.align_release < self.align_tolerance:
            raise ValueError('align_release must be >= align_tolerance')
        if self.align_release_high < self.align_tolerance_high:
            raise ValueError(
                'align_release_high must be >= align_tolerance_high')
        if self.align_high_height < self.align_low_height:
            raise ValueError('align_high_height must be >= align_low_height')


class PickupPlanner:
    """Velocity-only state machine from takeoff to drop-off and return."""

    def __init__(self, config, camera, ball_diameter, drop_ned,
                 home_ned=(0.0, 0.0), right_sign=1.0, forward_sign=1.0):
        """Create the planner; call :meth:`reset` before the first update."""
        self.config = config
        self.camera = camera
        self.ball_diameter = ball_diameter
        self.drop_ned = tuple(drop_ned)
        self.home_ned = tuple(home_ned)
        self.right_sign = right_sign
        self.forward_sign = forward_sign
        self.height = HeightEstimator(config.ground_height, config.height_gain)
        self.state = COMPLETE
        self.locked_id = None
        self.locked_memory_id = None
        self.ball_memory = {}
        self._next_memory_id = 1
        self.command = Command()
        self.descending = False
        self._target = None
        self._lost_since = None
        self._pause_until = 0.0

    # ------------------------------------------------------------------ API
    def reset(self, initial_height, now):
        """Restart the mission from ``TAKEOFF`` at ``initial_height`` m."""
        self.height.reset(initial_height)
        self.state = TAKEOFF
        self.locked_id = None
        self.locked_memory_id = None
        self.ball_memory = {}
        self._next_memory_id = 1
        self.command = Command()
        self.descending = False
        self._target = None
        self._lost_since = None
        self._pause_until = now

    def on_grab_landed(self, now):
        """Transition from ``GRAB_LAND`` to ``WAIT_TAKEOFF`` once disarmed."""
        if self.state == GRAB_LAND:
            self.height.reset(0.0)
            self.state = WAIT_TAKEOFF
            self.command = Command()
            self._pause_until = now

    def trigger_takeoff(self, now):
        """Resume mission after manual takeoff key in ``WAIT_TAKEOFF``."""
        if self.state != WAIT_TAKEOFF:
            return False
        self._mark_collected(self.locked_memory_id)
        self.locked_id = None
        self.locked_memory_id = None
        self._target = None
        self._lost_since = None
        self.descending = False
        self.height.reset(0.0)
        self.command = Command()
        self.state = GOTO_DROP
        self._pause_until = now
        return True

    def on_detections(self, observations, now, heading, pos_ned):
        """Associate observations 1-to-1 and fuse each ball with its EKF."""
        if self.state not in VISION_STATES or not observations:
            return

        ref_obs = pick_target(observations, self.camera, self.locked_id)
        if ref_obs is None and self.locked_memory_id in self.ball_memory:
            locked_mem = self.ball_memory[self.locked_memory_id]
            ref_obs = pick_target(observations, self.camera, locked_mem.track_id)
        if ref_obs is None:
            ref_obs = pick_target(observations, self.camera, None)
        if ref_obs is not None:
            measured = estimate_height(
                ref_obs.diameter_px, self.camera.fx, self.ball_diameter)
            if measured is not None:
                self.height.update(measured)

        cfg = self.config
        height = max(self.height.value, 0.15)
        euclid_gate = max(cfg.memory_merge_radius, 0.35 * height)
        id_sanity_gate = max(2.0 * cfg.memory_merge_radius, 1.2)

        raw_world = []
        for obs in observations:
            dn, de = ball_offset_ned(
                obs, self.camera, height, heading,
                self.right_sign, self.forward_sign)
            raw_world.append((pos_ned[0] + dn, pos_ned[1] + de))

        candidates = []
        for obs_idx, obs in enumerate(observations):
            raw_n, raw_e = raw_world[obs_idx]
            for mem_id, entry in self.ball_memory.items():
                dist = math.hypot(entry.world_n - raw_n, entry.world_e - raw_e)
                maha_sq = entry.ekf.mahalanobis_sq(
                    obs, self.camera, height, heading, pos_ned,
                    self.right_sign, self.forward_sign)
                if entry.track_id == obs.track_id and dist <= id_sanity_gate:
                    candidates.append((0, dist, obs_idx, mem_id))
                elif maha_sq <= cfg.ekf_gate_chi2 and dist <= euclid_gate:
                    candidates.append((1, maha_sq, obs_idx, mem_id))

        candidates.sort()
        used_obs = set()
        used_mem = set()
        for _, _, obs_idx, mem_id in candidates:
            if obs_idx in used_obs or mem_id in used_mem:
                continue
            obs = observations[obs_idx]
            entry = self.ball_memory[mem_id]
            entry.ekf.update(
                obs, self.camera, height, heading, pos_ned,
                self.right_sign, self.forward_sign)
            entry.track_id = obs.track_id
            entry.last_seen = now
            used_obs.add(obs_idx)
            used_mem.add(mem_id)

        for obs_idx, obs in enumerate(observations):
            if obs_idx in used_obs:
                continue
            raw_n, raw_e = raw_world[obs_idx]
            mem_id = f'mem_{self._next_memory_id}'
            self._next_memory_id += 1
            init_std = max(0.35, 0.20 * height)
            ekf = BallPositionEKF(
                raw_n, raw_e,
                init_std=init_std,
                process_var=cfg.ekf_process_var,
                pixel_std=cfg.ekf_pixel_std,
                max_updates=cfg.ekf_max_updates,
            )
            self.ball_memory[mem_id] = RememberedBall(
                memory_id=mem_id,
                track_id=obs.track_id,
                ekf=ekf,
                last_seen=now,
            )

        if self.locked_memory_id in self.ball_memory:
            locked_entry = self.ball_memory[self.locked_memory_id]
            self.locked_id = locked_entry.track_id
            self._target = {
                'id': locked_entry.track_id,
                'memory_id': locked_entry.memory_id,
                'time': locked_entry.last_seen,
            }

    def update(self, dt, now, pos_ned, flying=True):
        """Return the next :class:`Command`; call at a fixed rate."""
        cfg = self.config
        if flying:
            self.height.predict(-self.command.vd, dt)
        for entry in self.ball_memory.values():
            entry.ekf.predict(dt)

        handler = {
            TAKEOFF: self._takeoff,
            SEARCH: self._search,
            ALIGN_DESCEND: self._align_descend,
            GRAB_LAND: self._grab_land,
            WAIT_TAKEOFF: self._wait_takeoff,
            GOTO_DROP: self._goto_drop,
            DESCEND_DROP: self._descend_drop,
            DROP: self._drop,
            RTL: self._rtl,
        }.get(self.state)
        vn, ve, vu = handler(now, pos_ned) if handler else (0.0, 0.0, 0.0)

        wanted = limit_speed((vn, ve, -vu), cfg.max_speed)
        previous = (self.command.vn, self.command.ve, self.command.vd)
        smooth = slew_vector(previous, wanted, cfg.max_accel * dt)
        self.command = Command(*limit_speed(smooth, cfg.max_speed))
        return self.command

    # ------------------------------------------------------------- helpers
    def _vertical(self, target_height, low=None, high=None):
        """Proportional climb rate toward ``target_height`` (m/s, up)."""
        cfg = self.config
        low = -cfg.descend_speed if low is None else low
        high = cfg.climb_speed if high is None else high
        return clamp(
            cfg.kp_z * (target_height - self.height.value), low, high)

    def _horizontal(self, north_error, east_error):
        """Proportional horizontal velocity, capped at the speed limit."""
        gain = self.config.kp_xy
        vn, ve = gain * north_error, gain * east_error
        return limit_speed((vn, ve), self.config.max_speed)

    def _height_reached(self, target_height):
        return abs(self.height.value - target_height) <= (
            self.config.height_tolerance)

    def _align_thresholds(self):
        """Return (enter_tol, release_tol) scaled by height above the ball."""
        cfg = self.config
        height = self.height.value
        if height >= cfg.align_high_height:
            return cfg.align_tolerance_high, cfg.align_release_high
        if height <= cfg.align_low_height:
            return cfg.align_tolerance, cfg.align_release
        span = cfg.align_high_height - cfg.align_low_height
        ratio = (height - cfg.align_low_height) / span
        enter_tol = cfg.align_tolerance + ratio * (
            cfg.align_tolerance_high - cfg.align_tolerance)
        release_tol = cfg.align_release + ratio * (
            cfg.align_release_high - cfg.align_release)
        return enter_tol, release_tol

    def _enter(self, state, now):
        self.state = state
        self._pause_until = now + self.config.pause

    def _select_from_memory(self, now, pos_ned):
        """Pick the nearest remembered ball, preferring fresh non-deferred."""
        if not self.ball_memory:
            return None
        entries = list(self.ball_memory.values())
        fresh = [
            e for e in entries
            if now - e.last_seen <= self.config.obs_timeout
        ]
        ready_fresh = [e for e in fresh if now >= e.defer_until]
        ready_all = [e for e in entries if now >= e.defer_until]
        pool = ready_fresh or fresh or ready_all or entries
        return min(
            pool,
            key=lambda e: math.hypot(e.world_n - pos_ned[0], e.world_e - pos_ned[1]),
        )

    def _mark_collected(self, memory_id):
        """Remove a ball from memory only once pickup is complete."""
        if memory_id is not None:
            self.ball_memory.pop(memory_id, None)

    def _lock_target(self, chosen):
        """Lock onto ``chosen`` and enter ``ALIGN_DESCEND`` immediately."""
        self.locked_memory_id = chosen.memory_id
        self.locked_id = chosen.track_id
        self.descending = False
        self._lost_since = None
        self._target = {
            'id': chosen.track_id,
            'memory_id': chosen.memory_id,
            'time': chosen.last_seen,
        }
        self.state = ALIGN_DESCEND

    # -------------------------------------------------------------- states
    def _takeoff(self, now, pos_ned):
        cfg = self.config
        if self.height.value >= cfg.search_height - cfg.height_tolerance:
            self._enter(SEARCH, now)
            return 0.0, 0.0, 0.0
        return 0.0, 0.0, self._vertical(cfg.search_height)

    def _fresh_target(self, now):
        mem = self.ball_memory.get(self.locked_memory_id)
        if mem is None or now - mem.last_seen > self.config.obs_timeout:
            return None
        return mem

    def _search(self, now, pos_ned):
        cfg = self.config
        chosen = self._select_from_memory(now, pos_ned)
        if chosen is not None:
            self._lock_target(chosen)
            return self._align_descend(now, pos_ned)
        return 0.0, 0.0, self._vertical(cfg.search_height)

    def _align_descend(self, now, pos_ned):
        cfg = self.config
        mem = self.ball_memory.get(self.locked_memory_id)
        if mem is None:
            self.locked_id = None
            self.locked_memory_id = None
            self.descending = False
            self.state = SEARCH
            return 0.0, 0.0, 0.0

        if now - mem.last_seen > cfg.obs_timeout:
            if self._lost_since is None:
                self._lost_since = now
            self.descending = False
            elapsed = now - self._lost_since
            if elapsed > cfg.lost_timeout:
                mem.defer_until = now + cfg.memory_defer_sec
                self.locked_id = None
                self.locked_memory_id = None
                self._target = None
                self._lost_since = None
                self.state = SEARCH
                return 0.0, 0.0, 0.0

            lost_speed = cfg.max_speed * cfg.lost_speed_scale
            radius = min(0.18 + 0.015 * elapsed, 0.50)
            angle = 0.6 * elapsed
            goal_n = mem.world_n + radius * math.cos(angle)
            goal_e = mem.world_e + radius * math.sin(angle)
            vn, ve = limit_speed(
                (cfg.kp_xy * (goal_n - pos_ned[0]),
                 cfg.kp_xy * (goal_e - pos_ned[1])),
                lost_speed,
            )
            if math.hypot(vn, ve) < 0.6 * lost_speed:
                vn = -0.8 * lost_speed * math.sin(angle)
                ve = 0.8 * lost_speed * math.cos(angle)
            return vn, ve, 0.0

        self._lost_since = None
        north = mem.world_n - pos_ned[0]
        east = mem.world_e - pos_ned[1]
        error = math.hypot(north, east)

        enter_tol, release_tol = self._align_thresholds()
        if self.descending and error > release_tol:
            self.descending = False
        elif not self.descending and error < enter_tol:
            self.descending = True

        if self.height.value <= cfg.grab_height:
            self._enter(GRAB_LAND, now)
            return 0.0, 0.0, 0.0
        vn, ve = self._horizontal(north, east)
        vu = -cfg.descend_speed if self.descending else 0.0
        return vn, ve, vu

    def _grab_land(self, now, pos_ned):
        return 0.0, 0.0, 0.0

    def _wait_takeoff(self, now, pos_ned):
        return 0.0, 0.0, 0.0

    def _navigate(self, goal_ned, goal_height, pos_ned):
        """Climb first, then fly horizontally; return (vn, ve, vu, done)."""
        cfg = self.config
        vu = self._vertical(goal_height)
        north = goal_ned[0] - pos_ned[0]
        east = goal_ned[1] - pos_ned[1]
        distance = math.hypot(north, east)
        high_enough = self.height.value >= goal_height - cfg.transit_gate
        vn, ve = self._horizontal(north, east) if high_enough else (0.0, 0.0)
        done = (distance <= cfg.xy_tolerance
                and self._height_reached(goal_height))
        return vn, ve, vu, done

    def _goto_drop(self, now, pos_ned):
        vn, ve, vu, done = self._navigate(
            self.drop_ned, self.config.transit_height, pos_ned)
        if done:
            self.state = DESCEND_DROP
        return vn, ve, vu

    def _descend_drop(self, now, pos_ned):
        cfg = self.config
        north = self.drop_ned[0] - pos_ned[0]
        east = self.drop_ned[1] - pos_ned[1]
        vn, ve = self._horizontal(north, east)
        vu = self._vertical(cfg.drop_height)
        if (math.hypot(north, east) <= cfg.xy_tolerance
                and self._height_reached(cfg.drop_height)):
            self._enter(DROP, now)
            return 0.0, 0.0, 0.0
        return vn, ve, vu

    def _drop(self, now, pos_ned):
        if now >= self._pause_until:
            if self.config.continue_from_memory and self.ball_memory:
                self.state = SEARCH
            else:
                self.state = RTL
        return 0.0, 0.0, 0.0

    def _rtl(self, now, pos_ned):
        vn, ve, vu, done = self._navigate(
            self.home_ned, self.config.transit_height, pos_ned)
        if done:
            self.state = LANDING
            return 0.0, 0.0, 0.0
        return vn, ve, vu

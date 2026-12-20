"""
Vision-guided, velocity-controlled ball pickup logic (no ROS dependency).

The planner never commands a position.  Every cycle it returns a NED velocity
that is clamped to ``MAX_SPEED`` (20 cm/s, as a 3D vector norm) and rate
limited.  Height is not taken from a PX4 reference: it is estimated from the
apparent size of a ball (known real diameter) in the downward camera, and
dead-reckoned from the commanded vertical velocity whenever no ball is seen.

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
GRAB = 'GRAB'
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


@dataclass
class RememberedBall:
    """
    Persistent world-frame (NED) record of a seen ball.

    Entries are never deleted on timeout, missed detections or target switch;
    they are removed only when the ball is picked up (``GRAB`` completed).
    """

    memory_id: str
    track_id: str
    world_n: float
    world_e: float
    last_seen: float
    rel_north: float
    rel_east: float
    seen_pos_n: float
    seen_pos_e: float
    defer_until: float = 0.0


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
    grab_height: float = 0.0
    transit_height: float = 2.0
    drop_height: float = 1.2
    kp_xy: float = 0.8
    kp_z: float = 0.6
    climb_speed: float = 0.20
    descend_speed: float = 0.15
    align_tolerance: float = 0.05
    align_release: float = 0.12
    height_tolerance: float = 0.10
    xy_tolerance: float = 0.30
    transit_gate: float = 0.30
    lost_timeout: float = 20.0
    obs_timeout: float = 0.6
    pause: float = 5.0
    max_accel: float = 0.4
    height_gain: float = 0.3
    ground_height: float = 0.2
    memory_merge_radius: float = 0.45
    memory_defer_sec: float = 5.0
    continue_from_memory: bool = True

    def __post_init__(self):
        """Enforce the 20 cm/s ceiling whatever the caller passes."""
        self.max_speed = clamp(self.max_speed, 0.0, MAX_SPEED)
        self.climb_speed = min(self.climb_speed, self.max_speed)
        self.descend_speed = min(self.descend_speed, self.max_speed)
        if self.align_release < self.align_tolerance:
            raise ValueError('align_release must be >= align_tolerance')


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

    def _remember_observation(self, obs, now, heading, pos_ned):
        """Store or update a ball in persistent memory (never expires)."""
        north, east = ball_offset_ned(
            obs, self.camera, self.height.value, heading,
            self.right_sign, self.forward_sign)
        world_n = pos_ned[0] + north
        world_e = pos_ned[1] + east

        match = None
        for entry in self.ball_memory.values():
            if entry.track_id == obs.track_id:
                match = entry
                break
        if match is None:
            best_dist = self.config.memory_merge_radius
            for entry in self.ball_memory.values():
                dist = math.hypot(entry.world_n - world_n, entry.world_e - world_e)
                if dist <= best_dist:
                    best_dist = dist
                    match = entry

        if match is not None:
            match.track_id = obs.track_id
            match.world_n = world_n
            match.world_e = world_e
            match.last_seen = now
            match.rel_north = north
            match.rel_east = east
            match.seen_pos_n = pos_ned[0]
            match.seen_pos_e = pos_ned[1]
            return match

        mem_id = f'mem_{self._next_memory_id}'
        self._next_memory_id += 1
        entry = RememberedBall(
            memory_id=mem_id,
            track_id=obs.track_id,
            world_n=world_n,
            world_e=world_e,
            last_seen=now,
            rel_north=north,
            rel_east=east,
            seen_pos_n=pos_ned[0],
            seen_pos_e=pos_ned[1],
        )
        self.ball_memory[mem_id] = entry
        return entry

    def on_detections(self, observations, now, heading, pos_ned):
        """Process one detector message (call whenever one arrives)."""
        if self.state not in VISION_STATES or not observations:
            return

        # Update height from the locked ball if visible, otherwise closest.
        ref_obs = pick_target(observations, self.camera, self.locked_id)
        if ref_obs is None and self.locked_memory_id in self.ball_memory:
            locked_mem = self.ball_memory[self.locked_memory_id]
            # Check if any observation is right over the locked memory position.
            ref_obs = pick_target(observations, self.camera, locked_mem.track_id)
        if ref_obs is None:
            ref_obs = pick_target(observations, self.camera, None)
        if ref_obs is not None:
            measured = estimate_height(
                ref_obs.diameter_px, self.camera.fx, self.ball_diameter)
            if measured is not None:
                self.height.update(measured)

        # Remember ALL detected balls in persistent world-frame memory.
        updated_entries = []
        for obs in observations:
            entry = self._remember_observation(obs, now, heading, pos_ned)
            updated_entries.append((obs, entry))

        # Keep locked target synced even if its tracker ID changed on reacquire.
        active_entry = None
        if self.locked_memory_id in self.ball_memory:
            locked_entry = self.ball_memory[self.locked_memory_id]
            if locked_entry.last_seen == now:
                active_entry = locked_entry
                self.locked_id = locked_entry.track_id
        elif updated_entries:
            closest_obs = pick_target(observations, self.camera, None)
            for obs, entry in updated_entries:
                if obs is closest_obs:
                    active_entry = entry
                    break

        if active_entry is not None:
            self._target = {
                'id': active_entry.track_id,
                'memory_id': active_entry.memory_id,
                'north': active_entry.rel_north,
                'east': active_entry.rel_east,
                'time': now,
                'pos': (active_entry.seen_pos_n, active_entry.seen_pos_e),
            }

    def update(self, dt, now, pos_ned, flying=True):
        """Return the next :class:`Command`; call at a fixed rate."""
        cfg = self.config
        if flying:
            self.height.predict(-self.command.vd, dt)

        handler = {
            TAKEOFF: self._takeoff,
            SEARCH: self._search,
            ALIGN_DESCEND: self._align_descend,
            GRAB: self._grab,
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

    def _enter(self, state, now):
        self.state = state
        self._pause_until = now + self.config.pause

    def _select_from_memory(self, now, pos_ned):
        """
        Pick the next target from persistent memory.

        Prefers currently visible balls (not deferred), then non-deferred
        remembered balls, and finally any remembered ball even if deferred.
        """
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
        """Remove a ball from memory ONLY once it has been picked up."""
        if memory_id is not None:
            self.ball_memory.pop(memory_id, None)

    # -------------------------------------------------------------- states
    def _takeoff(self, now, pos_ned):
        cfg = self.config
        if self.height.value >= cfg.search_height - cfg.height_tolerance:
            self._enter(SEARCH, now)
            return 0.0, 0.0, 0.0
        return 0.0, 0.0, self._vertical(cfg.search_height)

    def _fresh_target(self, now):
        target = self._target
        if target is None or now - target['time'] > self.config.obs_timeout:
            return None
        return target

    def _search(self, now, pos_ned):
        cfg = self.config
        chosen = self._select_from_memory(now, pos_ned)
        if chosen is not None:
            self.locked_memory_id = chosen.memory_id
            self.locked_id = chosen.track_id
            self.descending = False
            self._lost_since = None
            self._target = {
                'id': chosen.track_id,
                'memory_id': chosen.memory_id,
                'north': chosen.rel_north,
                'east': chosen.rel_east,
                'time': chosen.last_seen,
                'pos': (chosen.seen_pos_n, chosen.seen_pos_e),
            }
            self._enter(ALIGN_DESCEND, now)
            return 0.0, 0.0, 0.0
        return 0.0, 0.0, self._vertical(cfg.search_height)

    def _align_descend(self, now, pos_ned):
        cfg = self.config
        mem = self.ball_memory.get(self.locked_memory_id)
        target = self._fresh_target(now)
        if target is None or (
            mem is not None and target.get('memory_id') != mem.memory_id
        ):
            # Ball is currently not seen, but it STAYS in self.ball_memory.
            if self._lost_since is None:
                self._lost_since = now
            self.descending = False
            if now - self._lost_since > cfg.lost_timeout:
                if mem is not None:
                    # Keep in memory; only defer briefly so another target can
                    # be tried first if available.
                    mem.defer_until = now + cfg.memory_defer_sec
                self.locked_id = None
                self.locked_memory_id = None
                self._target = None
                self._lost_since = None
                self.state = SEARCH
                return 0.0, 0.0, 0.0
            if mem is not None:
                # Fly toward the remembered world NED position to reacquire it.
                north = mem.world_n - pos_ned[0]
                east = mem.world_e - pos_ned[1]
                vn, ve = self._horizontal(north, east)
                return vn, ve, 0.0
            return 0.0, 0.0, 0.0
        self._lost_since = None

        # Remove the distance already flown since the frame was taken.
        north = target['north'] - (pos_ned[0] - target['pos'][0])
        east = target['east'] - (pos_ned[1] - target['pos'][1])
        error = math.hypot(north, east)

        if self.descending and error > cfg.align_release:
            self.descending = False
        elif not self.descending and error < cfg.align_tolerance:
            self.descending = True

        if self.height.value <= cfg.grab_height:
            self._enter(GRAB, now)
            return 0.0, 0.0, 0.0
        vn, ve = self._horizontal(north, east)
        vu = -cfg.descend_speed if self.descending else 0.0
        return vn, ve, vu

    def _grab(self, now, pos_ned):
        if now >= self._pause_until:
            # Remove the ball from memory ONLY after pickup completes.
            self._mark_collected(self.locked_memory_id)
            self.locked_id = None
            self.locked_memory_id = None
            self._target = None
            self.state = GOTO_DROP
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

"""Live jogging: turn base-frame velocity requests into joint targets, one segment at a time.

No ROS and no serial port here (bridge.py streams the targets), so it can be tested on its own.
The design is docs/controller_jog_plan.md, section 5 and "Camera-frame limits".

The request is in the base frame: wrist (Yaw axis) x/y velocity, camera height velocity, camera
heading rate (pan), Pitch rate and Focus rate. The speed and acceleration limits are on the
CAMERA (arm.yaml's jog: section), not on the joints, so the wrist moves at the same speed
anywhere in the reach. The joints' max_velocity / max_accel are only a hardware limit.
Each step (one board segment, 20 ms):

1. Ramp the camera velocity toward the request: x/y as one vector (speeding up, slowing down
   and turning all count against the lateral accel), Z, pan, tilt and focus each on their own.
2. Lateral limit: shorten this step's change in x/y velocity until Theta and R can follow it,
   then cut the speed (keeping the direction) to what the joints allow this step and to the
   lookahead: along the line the wrist is heading, the fastest speed from which every joint
   (Theta, R, Yaw) can stay within its max_velocity / max_accel, slowing down only along the
   line (time-optimal path parameterization, backward pass). Passing close to the Theta axis
   needs Theta and Yaw to turn and accelerate fast, so that is where it slows, early enough,
   and the path stays straight.
3. x/y -> joint velocities: Theta and R (polar); Yaw turns opposite to Theta so the camera
   keeps its heading (heading lock). Pan gives way to that: it gets what is left of Yaw's
   speed and acceleration.
4. Brake for limits: no joint may go faster toward a limit than it can stop from. R's limits
   are the reach ring, so pushing into the ring at an angle drops only the R part and the
   wrist slides around the edge.
5. Last-resort guard (normally idle): scale every joint down if one would pass its
   max_velocity, then move toward the target by one fraction for every joint, the largest that
   keeps each within its max_accel.
6. Accumulate the target in x/y/heading (not in joint positions), then convert exactly, so
   straight lines stay straight and the heading doesn't drift. The camera velocity for the next
   step's ramp is what was actually moved.

The geometry (wrist offset from the Theta axis, axis directions) is measured from the URDF by
camera_path_ik's ArmModel, like the IK.
"""

import math
from dataclasses import dataclass

THETA, Z, R, YAW, PITCH, FOCUS = range(6)
JOINT_COUNT = 6
LATERAL, CAM_Z, PAN, TILT, CAM_FOCUS = range(5)   # JogLimits.speed / cam_accel order
STILL = 1e-9          # joint speed below this counts as stopped (units/s)
MIN_RADIUS = 1e-3     # m; the wrist must stay this far from the Theta axis
LOOKAHEAD_SAMPLES = 40
LOOKAHEAD_MARGIN = 0.005   # m past twice the lateral stopping distance
TINY = 1e-12
# The lateral planning uses this share of each joint's max_accel. It plans velocities at each
# step's start, but the board moves straight between targets, and near the Theta axis that
# segment velocity changes up to ~4% faster than the planned one.
PLAN_ACCEL = 0.95


class JogError(Exception):
    """The arm's layout or config doesn't suit jogging (the message says why)."""


def _sign(v):
    return 1.0 if v >= 0 else -1.0


def _wrap(angle):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _clamp(v, lo, hi):
    return min(hi, max(lo, v))


def _ramp(current, target, step):
    """Move `current` toward `target` by at most `step`."""
    return current + _clamp(target - current, -step, step)


def brake_speed(distance, accel, dt):
    """Fastest speed toward a limit `distance` away that can still stop on it, slowing by
    `accel` each step of `dt` (velocity updated before position, as in Jogger.step)."""
    if distance <= 0:
        return 0.0
    half = accel * dt / 2
    return -half + math.sqrt(half * half + 2 * accel * distance)


@dataclass
class JogGeometry:
    """Wrist position <-> Theta and R; camera heading <-> Theta and Yaw.

    Positions are in the base frame's x/y plane, measured from the Theta axis:
        phi (wrist angle) = phi_ref + theta_sign * (Theta - theta_ref)
        rho (wrist radius) = rho_ref + r_sign * (R - r_ref)
        heading = theta_sign * Theta + yaw_sign * Yaw   (up to a constant)
        height = z_sign * Z                             (up to a constant)
    """
    theta_ref: float
    phi_ref: float
    theta_sign: float     # +1 if +Theta turns counterclockwise seen from above (+z)
    r_ref: float
    rho_ref: float
    r_sign: float         # +1 if +R moves the wrist away from the Theta axis
    yaw_sign: float       # +1 if +Yaw turns counterclockwise seen from above
    z_sign: float         # +1 if +Z moves up

    @classmethod
    def from_model(cls, model):
        """Measure from a camera_path_ik ArmModel (joints Theta, Z, R, Yaw, Pitch)."""
        up = model.up
        if abs(abs(up[2]) - 1) > 1e-3:
            raise JogError('jogging needs the Theta axis along the base frame\'s z axis')
        theta_sign = _sign(up[2])
        g = model.yaw_point - model.base_point
        g = (g[0], g[1])                            # wrist offset at the reference pose
        r_dir = (model.r_dir[0], model.r_dir[1])
        if model.side_offset > MIN_RADIUS:
            raise JogError(f'the R slide passes {model.side_offset:.4f} m from the Theta '
                           'axis; jogging assumes it passes through it')
        near, _ = model.wrist_radius_range()
        if near < MIN_RADIUS:
            raise JogError('the wrist can reach the Theta axis, where Theta is undefined')
        along = g[0] * r_dir[0] + g[1] * r_dir[1]   # wrist position along the slide
        # Which way along the slide is "outward" over R's range (it can't flip: near > 0).
        lo, hi, r_ref = model.lower[2], model.upper[2], model.q_ref[2]
        mid = (lo + hi) / 2 if math.isfinite(lo) and math.isfinite(hi) else r_ref
        r_sign = _sign(along + mid - r_ref)
        out = (r_sign * r_dir[0], r_sign * r_dir[1])
        return cls(theta_ref=float(model.q_ref[0]),
                   phi_ref=math.atan2(out[1], out[0]),
                   theta_sign=theta_sign,
                   r_ref=float(model.q_ref[2]),
                   rho_ref=abs(along),
                   r_sign=r_sign,
                   yaw_sign=_sign(model.yaw_axis @ up) * theta_sign,
                   z_sign=_sign(model.z_dir[2]))

    def rho(self, r):
        return self.rho_ref + self.r_sign * (r - self.r_ref)

    def r_for(self, rho):
        return self.r_ref + self.r_sign * (rho - self.rho_ref)

    def phi(self, theta):
        return self.phi_ref + self.theta_sign * (theta - self.theta_ref)

    def heading(self, theta, yaw):
        return self.theta_sign * theta + self.yaw_sign * yaw

    def yaw_for(self, heading, theta):
        return self.yaw_sign * (heading - self.theta_sign * theta)


@dataclass
class JogLimits:
    """Joint limits in board order (Theta, Z, R, Yaw, Pitch, Focus), and the camera limits
    in the order lateral, z, pan, tilt, focus."""
    lower: list           # position limits; -inf / inf for none
    upper: list
    vmax: list            # max_velocity (hardware)
    accel: list           # max_accel (hardware)
    speed: list           # camera: full-stick speed
    cam_accel: list       # camera: acceleration


def _lookahead_rows(rho2, cross, dot, vmax_phi, accel_phi, vmax_r, accel_r):
    """At one point of a line: (q', q'', vmax, accel) for the joints the line moves, as
    derivatives of the wrist angle and radius with respect to distance along the line.
    Theta and Yaw both turn at the wrist angle's rate (heading lock), so they share one row
    with the tighter of their limits."""
    rho = math.sqrt(rho2)
    return ((cross / rho2, -2 * cross * dot / (rho2 * rho2), vmax_phi, accel_phi),
            (dot / rho, cross * cross / (rho2 * rho), vmax_r, accel_r))


def _bounds(rows, cam_accel):
    """Lines (a + b*w) bounding s_dot (the along-line acceleration) at one point, as functions
    of w = speed^2: each joint needs |q' s_dot + q'' w| <= accel. Returns (lower lines,
    upper lines, w cap from velocities and from joints the line doesn't move)."""
    lows, ups = [(-cam_accel, 0.0)], [(cam_accel, 0.0)]
    w_cap = math.inf
    for d1, d2, vmax, accel in rows:
        if abs(d1) > TINY:
            w_cap = min(w_cap, (vmax / abs(d1)) ** 2)
            lo, hi = -accel / d1, accel / d1      # at w = 0
            slope = -d2 / d1
            if d1 < 0:
                lo, hi = hi, lo
            lows.append((lo, slope))
            ups.append((hi, slope))
        elif abs(d2) > TINY:
            w_cap = min(w_cap, accel / abs(d2))
    return lows, ups, w_cap


def _max_feasible_w(lows, ups, w_cap):
    """Largest w with some s_dot inside every bound (0 is always feasible)."""
    w = w_cap
    for a_lo, b_lo in lows:
        for a_hi, b_hi in ups:
            if b_lo - b_hi > TINY:       # lower line climbs past the upper one
                w = min(w, (a_hi - a_lo) / (b_lo - b_hi))
    return max(0.0, w)


class Jogger:
    """The commanded state of a jog. start() at the board's position, then step() once per
    segment; each step returns the joint targets at the end of that segment."""

    def __init__(self, geometry, limits, dt=0.02):
        self.g = geometry
        self.lim = limits
        self.dt = dt
        self.q = None                       # joint targets, board order
        # The limits this jog keeps to: the configured ones, widened to wherever a joint
        # started outside them, and narrowed back as it moves in (it may only move inward).
        self.lower = list(limits.lower)
        self.upper = list(limits.upper)
        self.qd = [0.0] * JOINT_COUNT       # joint velocities of the last step (as moved)
        # The same, as planned at the step's start (what the next step ramps from: near the
        # Theta axis the velocity moved over a step is about half a step's acceleration
        # ahead of it, and ramping from that would add the difference every step).
        self.qd_plan = [0.0] * JOINT_COUNT
        self.x = self.y = self.heading = 0.0
        self.cam = [0.0] * 6                # camera velocity: vx, vy, vz, pan, tilt, focus
        lo, hi = sorted((geometry.rho(limits.lower[R]), geometry.rho(limits.upper[R])))
        self.ring = (max(lo, MIN_RADIUS), hi)

    # ----- state ---------------------------------------------------------

    def start(self, q):
        """Begin at joint positions q (board order, joint units), standing still."""
        self.q = [float(v) for v in q]
        # A joint outside its limits is NOT clamped (that would jump it back in one segment,
        # far past its max_velocity: the board refuses it as TOO_FAST). It may move only back
        # toward its range, at the usual speeds; the bridge stretches the board's LIMITS.
        self._track_limits()
        self.qd = [0.0] * JOINT_COUNT
        self.qd_plan = [0.0] * JOINT_COUNT
        self.cam = [0.0] * 6
        self._set_xy(self.q[THETA], self.q[R])
        self.heading = self.g.heading(self.q[THETA], self.q[YAW])

    def _track_limits(self):
        self.lower = [min(lo, q) for lo, q in zip(self.lim.lower, self.q)]
        self.upper = [max(hi, q) for hi, q in zip(self.lim.upper, self.q)]

    def outside_limits(self):
        """Board indexes of the joints currently outside the configured limits."""
        return [i for i in range(JOINT_COUNT)
                if not self.lim.lower[i] - 1e-9 <= self.q[i] <= self.lim.upper[i] + 1e-9]

    def _set_xy(self, theta, r):
        phi, rho = self.g.phi(theta), self.g.rho(r)
        self.x, self.y = rho * math.cos(phi), rho * math.sin(phi)

    @property
    def moving(self):
        return any(abs(v) > STILL for v in self.qd)

    # ----- step 1: the camera ramp -------------------------------------------

    def _desired(self, request):
        """The camera velocity the request asks for (full stick = the jog speeds)."""
        lim = self.lim
        vx, vy, vz, pan, tilt, focus = (_clamp(float(v), -1.0, 1.0) for v in request)
        n = math.hypot(vx, vy)
        if n > 1:                            # a diagonal is no faster than straight
            vx, vy = vx / n, vy / n
        s = lim.speed
        # Z, tilt and focus each drive one joint: never ask it for more than it can do.
        return [vx * s[LATERAL], vy * s[LATERAL],
                vz * min(s[CAM_Z], lim.vmax[Z]),
                pan * min(s[PAN], lim.vmax[YAW]),
                tilt * min(s[TILT], lim.vmax[PITCH]),
                focus * min(s[CAM_FOCUS], lim.vmax[FOCUS])]

    def _ramped(self, want):
        """Step 1: move the camera velocity toward `want` within the camera accelerations."""
        lim, dt, cam = self.lim, self.dt, self.cam
        dvx, dvy = want[0] - cam[0], want[1] - cam[1]
        n = math.hypot(dvx, dvy)
        step = lim.cam_accel[LATERAL] * dt
        if n > step:
            dvx, dvy = dvx * step / n, dvy * step / n
        out = [cam[0] + dvx, cam[1] + dvy, 0.0, 0.0, 0.0, 0.0]
        out[2] = _ramp(cam[2], want[2], min(lim.cam_accel[CAM_Z], lim.accel[Z]) * dt)
        out[3] = _ramp(cam[3], want[3], lim.cam_accel[PAN] * dt)
        out[4] = _ramp(cam[4], want[4], min(lim.cam_accel[TILT], lim.accel[PITCH]) * dt)
        out[5] = _ramp(cam[5], want[5], min(lim.cam_accel[CAM_FOCUS], lim.accel[FOCUS]) * dt)
        return out

    # ----- step 2: the lateral lookahead ------------------------------------

    def lateral_speed_limit(self, ux, uy, pan_rate=0.0):
        """Fastest wrist speed along unit direction (ux, uy) from the current position from
        which Theta, R and Yaw can all stay within max_velocity / max_accel while slowing (if
        needed) along the same straight line. At most the lateral jog speed."""
        lim = self.lim
        s_max = lim.speed[LATERAL]
        a_cam = lim.cam_accel[LATERAL]
        vmax_phi = min(lim.vmax[THETA], max(0.0, lim.vmax[YAW] - abs(pan_rate)))
        accel_phi = PLAN_ACCEL * min(lim.accel[THETA], lim.accel[YAW])
        vmax_r, accel_r = lim.vmax[R], PLAN_ACCEL * lim.accel[R]
        x0, y0 = self.x, self.y
        cross = x0 * uy - y0 * ux            # constant along the line
        dot0 = x0 * ux + y0 * uy
        rho0_2 = x0 * x0 + y0 * y0

        # Far enough to stop twice over at the lateral accel; shorter where the line leaves
        # the reach ring (the ring brake in step 4 takes over there).
        length = s_max * s_max / a_cam + LOOKAHEAD_MARGIN
        end_free = False
        exit_at = self._ring_exit(rho0_2, dot0)
        if exit_at < length:
            length, end_free = exit_at, True
        if length <= TINY:
            return s_max
        h = length / LOOKAHEAD_SAMPLES

        def bounds_at(sigma):
            dot = dot0 + sigma
            rho2 = rho0_2 + 2 * sigma * dot0 + sigma * sigma
            rows = _lookahead_rows(rho2, cross, dot, vmax_phi, accel_phi, vmax_r, accel_r)
            return _bounds(rows, a_cam)

        lows, ups, cap = bounds_at(length)
        w = min(s_max * s_max, _max_feasible_w(lows, ups, cap)) if end_free else 0.0
        for k in range(LOOKAHEAD_SAMPLES - 1, -1, -1):
            lows, ups, cap = bounds_at(k * h)
            w_k = min(s_max * s_max, _max_feasible_w(lows, ups, cap))
            # Slowing as hard as allowed over h must reach w: w_k + 2 h s_dot_min <= w.
            for a, b in lows:
                k_coef = 1 + 2 * h * b
                if k_coef > TINY:
                    w_k = min(w_k, (w - 2 * h * a) / k_coef)
            w = max(0.0, w_k)
        return math.sqrt(w)

    def _ring_exit(self, rho0_2, dot0):
        """Distance along the line until the wrist leaves the reach ring (inf: never)."""
        best = math.inf
        for radius in self.ring:
            # rho^2(sigma) = rho0^2 + 2 sigma dot0 + sigma^2 = radius^2
            disc = dot0 * dot0 - (rho0_2 - radius * radius)
            if disc < 0:
                continue
            root = math.sqrt(disc)
            for sigma in (-dot0 - root, -dot0 + root):
                if sigma > TINY:
                    best = min(best, sigma)
        if self.ring[1] ** 2 - rho0_2 <= TINY and dot0 >= 0:   # on the outer edge, outward
            best = 0.0
        if rho0_2 - self.ring[0] ** 2 <= TINY and dot0 <= 0:   # on the inner edge, inward
            best = 0.0
        return best

    def _limit_lateral(self, cam):
        """Step 2: limit the ramped x/y velocity to what Theta and R can follow.

        First the change from the last step's velocity is shortened (one fraction, so turning
        just takes a little longer) until Theta and R can follow it within max_accel. Then,
        if the joints still can't follow, or the lookahead says the line ahead needs it, the
        speed is cut keeping its direction, so the line stays straight. Only that second part
        can slow the wrist faster than the lateral accel, and only where the joints force it
        (close to the Theta axis)."""
        lim, dt, g = self.lim, self.dt, self.g
        rho2 = self.x * self.x + self.y * self.y
        rho = math.sqrt(rho2)
        # Joint velocity per unit of (vx, vy) at this pose, and the change allowed this step
        # (with the PLAN_ACCEL margin, so the guard in step 5 stays idle).
        rows = ((THETA, g.theta_sign * -self.y / rho2, g.theta_sign * self.x / rho2),
                (R, g.r_sign * self.x / rho, g.r_sign * self.y / rho))
        cx, cy = self.cam[0], self.cam[1]
        dx, dy = cam[0] - cx, cam[1] - cy
        frac = 1.0
        for i, jx, jy in rows:
            step = PLAN_ACCEL * lim.accel[i] * dt
            a = jx * cx + jy * cy - self.qd_plan[i]     # change if the velocity is kept
            b = jx * dx + jy * dy
            if abs(a) > step or abs(b) <= TINY:
                continue                    # keeping it is already too much: cut below
            frac = min(frac, ((step if b > 0 else -step) - a) / b)
        vx, vy = cx + max(0.0, frac) * dx, cy + max(0.0, frac) * dy
        s = math.hypot(vx, vy)
        if s <= TINY:
            cam[0] = cam[1] = 0.0
            return
        ux, uy = vx / s, vy / s
        allowed = self.lateral_speed_limit(ux, uy, cam[3])
        # This step along (ux, uy): Theta and R may change by at most the allowed step from
        # the velocities planned last step. Close to the Theta axis that can mean slowing
        # down even though `allowed` is the current speed. (Yaw: pan gives way.)
        for i, jx, jy in rows:
            k = jx * ux + jy * uy
            if abs(k) <= TINY:
                continue
            step = PLAN_ACCEL * lim.accel[i] * dt
            top = (self.qd_plan[i] + step) / k if k > 0 else (self.qd_plan[i] - step) / k
            allowed = min(allowed, max(0.0, top), lim.vmax[i] / abs(k))
        if s > allowed:
            vx, vy = vx * allowed / s, vy * allowed / s
        cam[0], cam[1] = vx, vy

    # ----- steps 3 to 5 ------------------------------------------------------

    def _joint_velocities(self, cam):
        """Step 3: camera velocity -> joint velocities at the current pose. Pan gets what is
        left of Yaw's speed and acceleration after the heading lock."""
        g, lim, dt = self.g, self.lim, self.dt
        rho2 = self.x * self.x + self.y * self.y
        vx, vy = cam[0], cam[1]
        phi_rate = (self.x * vy - self.y * vx) / rho2
        rho_rate = (self.x * vx + self.y * vy) / math.sqrt(rho2)
        # Yaw = yaw_sign * (pan - phi_rate) must stay within Yaw's limits.
        y_lo = max(-lim.vmax[YAW], self.qd_plan[YAW] - lim.accel[YAW] * dt)
        y_hi = min(lim.vmax[YAW], self.qd_plan[YAW] + lim.accel[YAW] * dt)
        p_lo = phi_rate + g.yaw_sign * (y_lo if g.yaw_sign > 0 else y_hi)
        p_hi = phi_rate + g.yaw_sign * (y_hi if g.yaw_sign > 0 else y_lo)
        if p_lo <= p_hi:
            cam[3] = _clamp(cam[3], p_lo, p_hi)
        qd = [0.0] * JOINT_COUNT
        qd[THETA] = g.theta_sign * phi_rate
        qd[R] = g.r_sign * rho_rate
        qd[YAW] = g.yaw_sign * (cam[3] - phi_rate)     # heading lock
        qd[Z] = g.z_sign * cam[2]
        qd[PITCH] = cam[4]
        qd[FOCUS] = cam[5]
        return qd

    def target_velocities(self, request):
        """Joint velocities this step aims for (steps 1 to 3, before limit braking)."""
        cam = self._ramped(self._desired(request))
        self._limit_lateral(cam)
        return self._joint_velocities(cam)

    def _brake_range(self, i):
        """(slowest, fastest) velocity for joint i that can still stop inside its limits."""
        a, dt, q = self.lim.accel[i], self.dt, self.q[i]
        lo, hi = self.lower[i], self.upper[i]
        fast = brake_speed(hi - q, a, dt) if math.isfinite(hi) else math.inf
        slow = -brake_speed(q - lo, a, dt) if math.isfinite(lo) else -math.inf
        return slow, fast

    def _brake(self, qd):
        """Step 4: limit each joint's target velocity so it can stop at its limits."""
        g = self.g
        heading_rate = g.theta_sign * qd[THETA] + g.yaw_sign * qd[YAW]
        for i in (THETA, Z, R, PITCH, FOCUS):
            lo, hi = self._brake_range(i)
            qd[i] = min(hi, max(lo, qd[i]))
        # Keep the heading lock with whatever Theta is left; if Yaw itself is at a limit,
        # stop the sideways motion (Theta) that needs it, then give up the heading.
        qd[YAW] = g.yaw_sign * (heading_rate - g.theta_sign * qd[THETA])
        lo, hi = self._brake_range(YAW)
        if not lo <= qd[YAW] <= hi:
            qd[YAW] = min(hi, max(lo, qd[YAW]))
            t_lo, t_hi = self._brake_range(THETA)
            theta = g.theta_sign * (heading_rate - g.yaw_sign * qd[YAW])
            qd[THETA] = min(t_hi, max(t_lo, theta))
        return qd

    def _guard(self, want):
        """Step 5: hardware limits, whatever the steps before asked for."""
        lim, dt = self.lim, self.dt
        scale = 1.0
        for v, vmax in zip(want, lim.vmax):
            if abs(v) > vmax:
                scale = min(scale, vmax / abs(v))
        want = [v * scale for v in want]
        # One fraction for every joint keeps the motion's direction.
        frac = 1.0
        for i in range(JOINT_COUNT):
            change = abs(want[i] - self.qd_plan[i])
            if change > lim.accel[i] * dt * (1 + 1e-9):
                frac = min(frac, lim.accel[i] * dt / change)
        qd = [p + frac * (w - p) for p, w in zip(self.qd_plan, want)]
        # A joint the shared fraction slowed too little to stop at its limit brakes on its
        # own (as hard as its max_accel allows), and never steps past the limit.
        for i in range(JOINT_COUNT):
            lo, hi = self._brake_range(i)
            step = lim.accel[i] * dt
            if qd[i] > hi:
                qd[i] = max(hi, min(qd[i], self.qd_plan[i] - step))
            elif qd[i] < lo:
                qd[i] = min(lo, max(qd[i], self.qd_plan[i] + step))
        return qd

    # ----- one step --------------------------------------------------------

    def step(self, request):
        """Advance one segment toward `request` (6 values, -1..1: vx, vy, vz, pan, tilt,
        focus). Returns the joint targets (board order, joint units) at its end."""
        dt, lim, g = self.dt, self.lim, self.g
        qd = self._guard(self._brake(self.target_velocities(request)))

        # Step 6: accumulate in x/y and heading, then convert exactly.
        phi_rate = g.theta_sign * qd[THETA]
        rho_rate = g.r_sign * qd[R]
        old = self.q
        new = list(old)
        x0, y0, heading0 = self.x, self.y, self.heading
        clamped_joints = set()
        if phi_rate or rho_rate:            # standing still: no round trip through x/y
            rho = math.hypot(self.x, self.y)
            phi = math.atan2(self.y, self.x)
            c, s = math.cos(phi), math.sin(phi)
            self.x += (rho_rate * c - rho * phi_rate * s) * dt
            self.y += (rho_rate * s + rho * phi_rate * c) * dt
            new_phi = math.atan2(self.y, self.x)
            # Unwrap: the angle nearest the last one, so Theta keeps turning past +-pi.
            new[THETA] = old[THETA] + g.theta_sign * _wrap(new_phi - g.phi(old[THETA]))
            new[R] = g.r_for(math.hypot(self.x, self.y))
            clamped = [min(self.upper[i], max(self.lower[i], new[i])) for i in (THETA, R)]
            if clamped != [new[THETA], new[R]]:
                clamped_joints |= {THETA, R}
                new[THETA], new[R] = clamped
                self._set_xy(new[THETA], new[R])
        if qd[YAW] or phi_rate:
            self.heading += (phi_rate + g.yaw_sign * qd[YAW]) * dt
            new[YAW] = g.yaw_for(self.heading, new[THETA])
            clamped = min(self.upper[YAW], max(self.lower[YAW], new[YAW]))
            if clamped != new[YAW]:
                clamped_joints.add(YAW)
                new[YAW] = clamped
                self.heading = g.heading(new[THETA], clamped)
        for i in (Z, PITCH, FOCUS):
            free = old[i] + qd[i] * dt
            new[i] = min(self.upper[i], max(self.lower[i], free))
            if new[i] != free:
                clamped_joints.add(i)

        self.qd = [(b - a) / dt for a, b in zip(old, new)]
        # A joint a limit cut short ramps on from what it really moved.
        self.qd_plan = [self.qd[i] if i in clamped_joints else qd[i] for i in range(JOINT_COUNT)]
        self.q = new
        self._track_limits()
        # The camera velocity actually moved, for the next step's ramp.
        self.cam = [(self.x - x0) / dt, (self.y - y0) / dt, g.z_sign * self.qd[Z],
                    (self.heading - heading0) / dt, self.qd[PITCH], self.qd[FOCUS]]
        return list(new)


def jog_limits(config, model):
    """JogLimits from arm_config's config and an ArmModel. Position limits are the tighter of
    the config's (what the board enforces) and the URDF's (the arm's real travel, e.g. the
    reach ring), so jogging stays on the arm even while the config's limits are opened up."""
    if getattr(config, 'jog', None) is None:
        raise JogError('arm.yaml has no jog: section (the camera speed/accel limits)')
    lower, upper = [], []
    for i, j in enumerate(config.joints):
        lo, hi = j.min, j.max
        if i < len(model.lower):            # Focus isn't in the URDF
            lo, hi = max(lo, float(model.lower[i])), min(hi, float(model.upper[i]))
        lower.append(lo)
        upper.append(hi)
    jog = config.jog
    axes = (jog.lateral, jog.z, jog.pan, jog.tilt, jog.focus)
    return JogLimits(lower=lower, upper=upper,
                     vmax=[j.max_velocity for j in config.joints],
                     accel=[j.max_accel for j in config.joints],
                     speed=[a.speed for a in axes], cam_accel=[a.accel for a in axes])

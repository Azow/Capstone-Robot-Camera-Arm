"""Live jogging: turn base-frame velocity requests into joint targets, one segment at a time.

No ROS and no serial port here (bridge.py streams the targets), so it can be tested on its own.
The design is docs/controller_jog_plan.md, section 5.

The request is in the base frame: wrist (Yaw axis) x/y velocity, camera height velocity, camera
heading rate (pan), Pitch rate and Focus rate. Each step (one board segment, 20 ms):

1. Request -> joint velocities at the current pose. x/y become Theta and R (polar), and Yaw
   turns opposite to Theta so the camera keeps its heading (heading lock).
2. Scale the whole request down if any joint would pass its jog speed cap. Scaling all of it
   by one number keeps the direction.
3. Brake for limits: no joint may go faster toward a limit than it can stop from. R's limits
   are the reach ring, so pushing into the ring at an angle drops only the R part and the
   wrist slides around the edge.
4. Move from the previous joint velocities toward that target by one fraction for every
   joint, the largest that keeps each within its max_accel.
5. Accumulate the target in x/y/heading (not in joint positions), then convert exactly, so
   straight lines stay straight and the heading doesn't drift.

The geometry (wrist offset from the Theta axis, axis directions) is measured from the URDF by
camera_path_ik's ArmModel, like the IK.
"""

import math
from dataclasses import dataclass

THETA, Z, R, YAW, PITCH, FOCUS = range(6)
JOINT_COUNT = 6
STILL = 1e-9          # joint speed below this counts as stopped (units/s)
MIN_RADIUS = 1e-3     # m; the wrist must stay this far from the Theta axis


class JogError(Exception):
    """The arm's layout doesn't suit jogging (the message says why)."""


def _sign(v):
    return 1.0 if v >= 0 else -1.0


def _wrap(angle):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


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
    """Per joint, in board order (Theta, Z, R, Yaw, Pitch, Focus)."""
    lower: list           # position limits; -inf / inf for none
    upper: list
    accel: list           # max_accel
    cap: list             # jog speed cap
    speed: list           # full-stick speed per request axis: xy, xy, z, pan, tilt, focus


class Jogger:
    """The commanded state of a jog. start() at the board's position, then step() once per
    segment; each step returns the joint targets at the end of that segment."""

    def __init__(self, geometry, limits, dt=0.02):
        self.g = geometry
        self.lim = limits
        self.dt = dt
        self.q = None                       # joint targets, board order
        self.qd = [0.0] * JOINT_COUNT       # joint velocities of the last step
        self.x = self.y = self.heading = 0.0

    # ----- state ---------------------------------------------------------

    def start(self, q):
        """Begin at joint positions q (board order, joint units), standing still."""
        self.q = [float(v) for v in q]
        for i in range(JOINT_COUNT):        # a board slightly outside the limits: clamp
            self.q[i] = min(self.lim.upper[i], max(self.lim.lower[i], self.q[i]))
        self.qd = [0.0] * JOINT_COUNT
        self._set_xy(self.q[THETA], self.q[R])
        self.heading = self.g.heading(self.q[THETA], self.q[YAW])

    def _set_xy(self, theta, r):
        phi, rho = self.g.phi(theta), self.g.rho(r)
        self.x, self.y = rho * math.cos(phi), rho * math.sin(phi)

    @property
    def moving(self):
        return any(abs(v) > STILL for v in self.qd)

    # ----- one step --------------------------------------------------------

    def target_velocities(self, request):
        """Joint velocities the request asks for at the current pose (steps 1 and 2)."""
        g, lim = self.g, self.lim
        vx, vy, vz, pan, tilt, focus = (max(-1.0, min(1.0, float(v))) for v in request)
        n = math.hypot(vx, vy)
        if n > 1:                            # a diagonal is no faster than straight
            vx, vy = vx / n, vy / n
        vx, vy = vx * lim.speed[0], vy * lim.speed[1]
        rho2 = self.x * self.x + self.y * self.y
        phi_rate = (self.x * vy - self.y * vx) / rho2
        rho_rate = (self.x * vx + self.y * vy) / math.sqrt(rho2)
        heading_rate = pan * lim.speed[3]
        qd = [0.0] * JOINT_COUNT
        qd[THETA] = g.theta_sign * phi_rate
        qd[R] = g.r_sign * rho_rate
        qd[YAW] = g.yaw_sign * (heading_rate - phi_rate)     # heading lock
        qd[Z] = g.z_sign * vz * lim.speed[2]
        qd[PITCH] = tilt * lim.speed[4]
        qd[FOCUS] = focus * lim.speed[5]
        scale = 1.0
        for v, cap in zip(qd, lim.cap):
            if abs(v) > cap:
                scale = min(scale, cap / abs(v))
        return [v * scale for v in qd]

    def _brake_range(self, i):
        """(slowest, fastest) velocity for joint i that can still stop inside its limits."""
        a, dt, q = self.lim.accel[i], self.dt, self.q[i]
        lo, hi = self.lim.lower[i], self.lim.upper[i]
        fast = brake_speed(hi - q, a, dt) if math.isfinite(hi) else math.inf
        slow = -brake_speed(q - lo, a, dt) if math.isfinite(lo) else -math.inf
        return slow, fast

    def _brake(self, qd):
        """Step 3: limit each joint's target velocity so it can stop at its limits."""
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

    def step(self, request):
        """Advance one segment toward `request` (6 values, -1..1: vx, vy, vz, pan, tilt,
        focus). Returns the joint targets (board order, joint units) at its end."""
        dt, lim, g = self.dt, self.lim, self.g
        want = self._brake(self.target_velocities(request))

        # Step 4: one fraction for every joint keeps the motion's direction.
        frac = 1.0
        for i in range(JOINT_COUNT):
            change = abs(want[i] - self.qd[i])
            if change > 0:
                frac = min(frac, lim.accel[i] * dt / change)
        qd = [p + frac * (w - p) for p, w in zip(self.qd, want)]
        # A joint the shared fraction slowed too little to stop at its limit brakes on its
        # own (as hard as its max_accel allows), and never steps past the limit.
        for i in range(JOINT_COUNT):
            lo, hi = self._brake_range(i)
            step = lim.accel[i] * dt
            if qd[i] > hi:
                qd[i] = max(hi, min(qd[i], self.qd[i] - step))
            elif qd[i] < lo:
                qd[i] = min(lo, max(qd[i], self.qd[i] + step))

        # Step 5: accumulate in x/y and heading, then convert exactly.
        phi_rate = g.theta_sign * qd[THETA]
        rho_rate = g.r_sign * qd[R]
        old = self.q
        new = list(old)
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
            clamped = [min(lim.upper[i], max(lim.lower[i], new[i])) for i in (THETA, R)]
            if clamped != [new[THETA], new[R]]:
                new[THETA], new[R] = clamped
                self._set_xy(new[THETA], new[R])
        if qd[YAW] or phi_rate:
            self.heading += (phi_rate + g.yaw_sign * qd[YAW]) * dt
            new[YAW] = g.yaw_for(self.heading, new[THETA])
            clamped = min(lim.upper[YAW], max(lim.lower[YAW], new[YAW]))
            if clamped != new[YAW]:
                new[YAW] = clamped
                self.heading = g.heading(new[THETA], clamped)
        for i in (Z, PITCH, FOCUS):
            new[i] = min(lim.upper[i], max(lim.lower[i], old[i] + qd[i] * dt))

        self.qd = [(b - a) / dt for a, b in zip(old, new)]
        self.q = new
        return list(new)


def jog_limits(config, model):
    """JogLimits from arm_bridge's config and an ArmModel. Position limits are the tighter of
    the config's (what the board enforces) and the URDF's (the arm's real travel, e.g. the
    reach ring), so jogging stays on the arm even while the config's limits are opened up."""
    lower, upper = [], []
    for i, j in enumerate(config.joints):
        lo, hi = j.min, j.max
        if i < len(model.lower):            # Focus isn't in the URDF
            lo, hi = max(lo, float(model.lower[i])), min(hi, float(model.upper[i]))
        lower.append(lo)
        upper.append(hi)
    caps = [j.jog_velocity for j in config.joints]
    missing = [j.name for j in config.joints if j.jog_velocity <= 0]
    if missing:
        raise JogError(f'no jog_velocity in the config for {", ".join(missing)}')
    return JogLimits(lower=lower, upper=upper,
                     accel=[j.max_accel for j in config.joints], cap=caps,
                     speed=[caps[R], caps[R], caps[Z], caps[YAW], caps[PITCH], caps[FOCUS]])

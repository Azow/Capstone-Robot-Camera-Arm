"""Controller readings -> jog requests, with the B lock. No ROS here, so it tests on its own.

docs/controller_jog_plan.md, section 3:
- Left stick: wrist x/y. LT/RT: Z down/up. Right stick: pan/tilt. LB/RB: focus far/near.
- Linear: each output is the stick deflection, -1..1 (arm_bridge scales by its jog caps).
- B toggles a lock. Locking outputs zeros at once (arm_bridge then ramps to a stop). Unlocking
  takes effect only once every stick, trigger and focus button is back at rest, so the arm
  can't jump the moment B is pressed.
- Starts locked, and locks again whenever the controller goes quiet for `timeout` or the
  caller asks (lock(), e.g. when Jog is switched on).
- A trigger is ignored until it has been seen at rest (joy can report a half-pressed reading
  until a trigger is first pressed; without this Z would move by itself).
"""

from dataclasses import dataclass

import yaml

ZERO = (0.0,) * 6   # vx, vy, vz, pan, tilt, focus


@dataclass
class Mapping:
    sticks: dict      # name -> (axis, sign) for x, y, pan, tilt
    trigger_rest: float
    trigger_full: float
    z_down: int       # trigger axes
    z_up: int
    lock: int         # buttons
    focus_far: int
    focus_near: int
    deadzone: float           # sticks
    trigger_deadzone: float
    timeout: float

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))

    @classmethod
    def from_dict(cls, d):
        sticks = {name: (int(s['axis']), float(s.get('sign', 1)))
                  for name, s in d['sticks'].items()}
        missing = {'x', 'y', 'pan', 'tilt'} - set(sticks)
        if missing:
            raise ValueError(f'controller mapping has no sticks for {sorted(missing)}')
        t, b = d['triggers'], d['buttons']
        return cls(sticks=sticks, trigger_rest=float(t['rest']), trigger_full=float(t['full']),
                   z_down=int(t['z_down']), z_up=int(t['z_up']), lock=int(b['lock']),
                   focus_far=int(b['focus_far']), focus_near=int(b['focus_near']),
                   deadzone=float(d.get('deadzone', 0.05)),
                   trigger_deadzone=float(d.get('trigger_deadzone', 0.05)),
                   timeout=float(d.get('timeout', 0.15)))


def _rescale(v, dz):
    """0 inside the deadzone, then rising from 0 at its edge to 1 at full travel (no jump)."""
    a = abs(v)
    if a < dz:
        return 0.0
    return min(1.0, (a - dz) / (1.0 - dz)) * (1.0 if v > 0 else -1.0)


def unrescale(v, dz):
    """The reading that _rescale turns into v (for a pad that should read back exactly)."""
    if v == 0:
        return 0.0
    return (dz + abs(v) * (1.0 - dz)) * (1.0 if v > 0 else -1.0)


def _get(values, index):
    return values[index] if 0 <= index < len(values) else 0.0


class Teleop:

    def __init__(self, mapping):
        self.m = mapping
        self.locked = True
        self.unlock_pending = False     # B pressed while locked; waiting for rest
        self._last_joy = None           # time of the last reading
        self._lock_was_down = False
        self._trigger_ready = {mapping.z_down: False, mapping.z_up: False}
        self._request = ZERO            # from the latest reading, before the lock

    def lock(self):
        self.locked = True
        self.unlock_pending = False

    def _dead(self, v):
        return _rescale(v, self.m.deadzone)

    def _trigger(self, axes, index):
        """How far a trigger is pressed, 0..1 (0 until it has been seen at rest)."""
        m = self.m
        raw = _get(axes, index)
        pressed = (m.trigger_rest - raw) / (m.trigger_rest - m.trigger_full)
        pressed = max(0.0, min(1.0, pressed))
        if pressed < m.trigger_deadzone:
            self._trigger_ready[index] = True
            return 0.0
        return _rescale(pressed, m.trigger_deadzone) if self._trigger_ready[index] else 0.0

    def on_joy(self, axes, buttons, now):
        """A controller reading. Returns the request to publish."""
        m = self.m
        self._last_joy = now

        def stick(name):
            axis, sign = m.sticks[name]
            return self._dead(sign * _get(axes, axis))

        far, near = _get(buttons, m.focus_far), _get(buttons, m.focus_near)
        self._request = (stick('x'), stick('y'),
                         self._trigger(axes, m.z_up) - self._trigger(axes, m.z_down),
                         stick('pan'), stick('tilt'),
                         float(bool(near)) - float(bool(far)))

        lock_down = bool(_get(buttons, m.lock))
        if lock_down and not self._lock_was_down:      # B pressed
            if self.locked:
                self.unlock_pending = True
            else:
                self.lock()
        self._lock_was_down = lock_down
        at_rest = not any(self._request) and not far and not near
        if self.locked and self.unlock_pending and at_rest:
            self.locked = False
            self.unlock_pending = False
        return self.output(now)

    def output(self, now):
        """The request to publish now: zeros if locked; locks if the controller went quiet."""
        if self._last_joy is None or now - self._last_joy > self.m.timeout:
            self.lock()     # controller lost: press B to unlock once it's back
            return ZERO
        return ZERO if self.locked else self._request

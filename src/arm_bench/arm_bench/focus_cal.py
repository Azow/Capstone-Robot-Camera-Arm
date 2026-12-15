"""Focus calibration (the Home & offset tab, FOCUS): the focus ring angle that makes a target
sharp at each of several known distances, turned into lens.yaml's `model: table` points.

The procedure: Home FOCUS, or Set home here with the ring at a stop (the board's reading is
then the Focus joint position camera_path_ik's lens model gives). 0 can be either end: the
infinity stop (the angle grows toward close focus) or the close-focus stop (it grows toward
infinity, as on the arm 2026-12-14); counts_from() tells which from the readings. Put a target
at each distance, jog until it is sharp, Record. Readings can be repeated; each distance keeps
their mean, and the spread shows how repeatable it was. Approach sharp focus from the same
side every time, so gear backlash doesn't land in the numbers.

The curve is the one camera_path_ik/lens.py builds from the table: linear in 1/distance between
the points, plus a point at infinity (1/d = 0): 0 when counting from the infinity stop, else
carried on from the two farthest points (infinity_angle), clamped at the nearest point. It is
repeated here so arm_bench needs no camera_path_ik; test_focus_cal.py checks the two agree.

No Qt here, so it tests on its own. Nothing writes lens.yaml: the points come as YAML to paste.
The readings are saved to a CSV (save / load), so closing the app doesn't lose them.
"""

import csv
import os
import time

DEFAULT_DISTANCES_CM = (70, 75, 80, 90, 100, 110, 120, 150)   # from the lens's 0.7 m min focus
CSV_FIELDS = ('time', 'distance_cm', 'angle_deg')
FAR_FIT = 4             # points the infinity end is fitted through (counting from close)


class FocusCalibration:

    def __init__(self, distances_cm=DEFAULT_DISTANCES_CM, throw_deg=None):
        self.throw_deg = throw_deg  # the lens's throw (lens.yaml throw_deg): Focus's range
        self.readings = {}          # distance, cm -> [angle, deg, ...] in the order recorded
        self.times = {}             # distance, cm -> [time.time() of each reading]
        for d in distances_cm:
            self.add_distance(d)

    # ----- editing ---------------------------------------------------------------------

    @property
    def distances(self):
        """Every distance, cm, nearest first."""
        return sorted(self.readings)

    def add_distance(self, distance_cm):
        """Add a distance (no readings yet); returns it as the float key used."""
        distance_cm = float(distance_cm)
        if not distance_cm > 0:
            raise ValueError('distance must be more than 0 cm')
        self.readings.setdefault(distance_cm, [])
        self.times.setdefault(distance_cm, [])
        return distance_cm

    def remove_distance(self, distance_cm):
        self.readings.pop(distance_cm, None)
        self.times.pop(distance_cm, None)

    def record(self, distance_cm, angle_deg, when=None):
        distance_cm = self.add_distance(distance_cm)
        self.readings[distance_cm].append(float(angle_deg))
        self.times[distance_cm].append(time.time() if when is None else float(when))

    def clear(self, distance_cm):
        if distance_cm in self.readings:
            self.readings[distance_cm] = []
            self.times[distance_cm] = []

    def undo(self, distance_cm):
        """Drop the last reading at this distance."""
        if self.readings.get(distance_cm):
            self.readings[distance_cm].pop()
            self.times[distance_cm].pop()

    # ----- results ---------------------------------------------------------------------

    def mean(self, distance_cm):
        values = self.readings.get(distance_cm) or []
        return sum(values) / len(values) if values else None

    def spread(self, distance_cm):
        """Largest minus smallest reading, deg (None with fewer than two)."""
        values = self.readings.get(distance_cm) or []
        return max(values) - min(values) if len(values) > 1 else None

    def points(self):
        """[(distance_cm, mean angle_deg)] of the distances with readings, nearest first."""
        return [(d, self.mean(d)) for d in self.distances if self.readings[d]]

    def counts_from(self):
        """Which end the angles count from, as the readings show it: 'infinity' (0 at the
        infinity stop, the angle shrinks as the distance grows), 'close' (0 at the close-focus
        stop, the angle grows with the distance), or None (fewer than two points, or no
        single direction)."""
        pts = self.points()
        steps = [a1 - a0 for (_, a0), (_, a1) in zip(pts, pts[1:])]
        if not steps:
            return None
        if all(x < 0 for x in steps):
            return 'infinity'
        if all(x > 0 for x in steps):
            return 'close'
        return None

    def infinity_angle(self):
        """(angle, deg, at the infinity end; how it was found). Counting from the infinity
        stop it is 0. Counting from the close stop it isn't measured: a straight line in
        1/distance (as the table interpolates, and as a helicoid lens behaves) is fitted
        through the farthest FAR_FIT points and carried on to 1/d = 0, capped at the lens's
        throw. Two points alone swing too much with one reading's error."""
        pts = self.points()
        if self.counts_from() != 'close' or len(pts) < 2:
            return 0.0, 'the infinity stop (0)'
        far = pts[-FAR_FIT:]
        xs = [1.0 / d for d, _ in far]
        ys = [a for _, a in far]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        slope = (sum((x - mx) * (y - my) for x, y in zip(xs, ys))
                 / sum((x - mx) ** 2 for x in xs))
        angle = my - slope * mx
        how = f'fitted through the {len(far)} farthest points'
        if self.throw_deg is not None and angle > self.throw_deg:
            angle = self.throw_deg
            how += f', capped at the {self.throw_deg:g} deg throw'
        angle = max(angle, pts[-1][1])   # never back past the farthest measured point
        return angle, how

    def problems(self):
        """Why the points can't make a lens table (empty when they can). lens.py needs the
        angle to change one way only with distance; Focus's limits are 0 to the throw."""
        pts = self.points()
        out = []
        if not pts:
            out.append('no distances recorded yet')
            return out
        for d, a in pts:
            if a < 0:
                out.append(f"{d:g} cm reads {a:.2f} deg: below 0, outside Focus's limits")
            elif self.throw_deg is not None and a > self.throw_deg:
                out.append(f'{d:g} cm reads {a:.2f} deg: past the {self.throw_deg:g} deg throw')
        if len(pts) > 1:
            trend = pts[-1][1] - pts[0][1]       # nearest to farthest
            word = 'grow' if trend > 0 else 'shrink'
            for (d0, a0), (d1, a1) in zip(pts, pts[1:]):
                if trend == 0 or (a1 - a0) * trend <= 0:
                    out.append(f'{d1:g} cm ({a1:.2f} deg) after {d0:g} cm ({a0:.2f} deg): the '
                               f'angles should {word} with the distance all the way')
        return out

    def curve(self, distance_cm):
        """Ring angle, deg, the lens table gives at distance_cm, as lens.py works it out
        (with infinity_angle as the .inf point). None if nothing is recorded."""
        pts = self.points()
        if not pts or distance_cm <= 0:
            return None
        far = self.infinity_angle()[0]
        table = [(0.0, far)] + sorted((1.0 / d, a) for d, a in pts)   # (1/cm, deg)
        x = 1.0 / distance_cm
        if x >= table[-1][0]:
            return table[-1][1]      # nearer than the nearest point: the close end
        for (x0, a0), (x1, a1) in zip(table, table[1:]):
            if x <= x1:
                return a0 + (a1 - a0) * (x - x0) / (x1 - x0)
        return table[-1][1]

    def snippet(self):
        """The lens.yaml lines: model: table, min_focus_m and the points (metres, deg)."""
        pts = self.points()
        far, how = self.infinity_angle()
        side = self.counts_from()
        zero = {'close': '0 = the close-focus stop (where Focus homes); the angle grows '
                         'toward infinity.',
                'infinity': '0 = the infinity stop (where Focus homes); the angle grows '
                            'toward close focus.'}.get(side, '0 = where Focus homes.')
        lines = [f'# Focus calibration, arm_bench {time.strftime("%Y-%m-%d %H:%M")}: the mean '
                 "of each distance's readings.",
                 f'# {zero}',
                 'model: table',
                 f'min_focus_m: {pts[0][0] / 100:g}' if pts else 'min_focus_m: 0.0',
                 'points:',
                 f'  - [.inf, {far:.2f}]'.ljust(28) + f'# {how}']
        for d, a in sorted(pts, reverse=True):
            n = len(self.readings[d])
            spread = self.spread(d)
            note = f'# {n} reading{"s" if n != 1 else ""}'
            if spread is not None:
                note += f', spread {spread:.2f} deg'
            lines.append(f'  - [{d / 100:g}, {a:.2f}]'.ljust(28) + note)
        return '\n'.join(lines) + '\n'

    # ----- the file --------------------------------------------------------------------

    def save(self, path):
        """Every reading, one row each, plus a row with no angle for each distance that has
        none, so the list of distances comes back too."""
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()
            for d in self.distances:
                if not self.readings[d]:
                    writer.writerow({'time': '', 'distance_cm': f'{d:g}', 'angle_deg': ''})
                for when, a in zip(self.times[d], self.readings[d]):
                    writer.writerow({'time': f'{when:.0f}', 'distance_cm': f'{d:g}',
                                     'angle_deg': f'{a:.4f}'})

    @classmethod
    def load(cls, path, throw_deg=None):
        """The saved calibration, or a new one with the default distances if there is no
        file. Raises ValueError for a file it can't read."""
        if not os.path.exists(path):
            return cls(throw_deg=throw_deg)
        cal = cls(distances_cm=(), throw_deg=throw_deg)
        try:
            with open(path, newline='') as f:
                for row in csv.DictReader(f):
                    d = cal.add_distance(row['distance_cm'])
                    if row.get('angle_deg'):
                        cal.record(d, float(row['angle_deg']),
                                   float(row['time']) if row.get('time') else 0.0)
        except (KeyError, TypeError, ValueError, csv.Error) as e:
            raise ValueError(f'{path}: not a focus calibration file ({e})') from None
        return cal

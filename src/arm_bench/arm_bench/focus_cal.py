"""Focus calibration (the Home & offset tab, FOCUS): the focus ring angle that makes a target
sharp at each of several known distances, turned into lens.yaml's `model: table` points.

The procedure: Home FOCUS (its stop_at is 0, the infinity stop, so the board's reading is the
lens ring angle camera_path_ik's lens model uses). Put a target at each distance, jog until it
is sharp, Record. Readings can be repeated; each distance keeps their mean, and the spread
shows how repeatable it was. Approach sharp focus from the same side every time (from the
infinity side), so gear backlash doesn't land in the numbers.

The curve is the one camera_path_ik/lens.py builds from the table: linear in 1/distance between
the points, with the infinity stop (angle 0) as the point at 1/d = 0, clamped at the nearest
point. It is repeated here so arm_bench needs no camera_path_ik; test_focus_cal.py checks the
two agree.

No Qt here, so it tests on its own. Nothing writes lens.yaml: the points come as YAML to paste.
The readings are saved to a CSV (save / load), so closing the app doesn't lose them.
"""

import csv
import os
import time

DEFAULT_DISTANCES_CM = (70, 75, 80, 90, 100, 110, 120, 150)   # from the lens's 0.7 m min focus
CSV_FIELDS = ('time', 'distance_cm', 'angle_deg')


class FocusCalibration:

    def __init__(self, distances_cm=DEFAULT_DISTANCES_CM):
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

    def problems(self):
        """Why the points can't make a lens table (empty when they can). lens.py needs the
        angle to grow as the distance gets closer, and above the infinity stop's 0."""
        pts = self.points()
        out = []
        if not pts:
            out.append('no distances recorded yet')
        for d, a in pts:
            if a <= 0:
                out.append(f'{d:g} cm reads {a:.2f} deg: at or past the infinity stop (0)')
        for (d0, a0), (d1, a1) in zip(pts, pts[1:]):
            if a1 >= a0:
                out.append(f'{d1:g} cm ({a1:.2f} deg) should be less than {d0:g} cm '
                           f'({a0:.2f} deg): farther focuses nearer the infinity stop')
        return out

    def curve(self, distance_cm):
        """Ring angle, deg, the lens table gives at distance_cm, as lens.py works it out.
        None if nothing is recorded."""
        pts = self.points()
        if not pts or distance_cm <= 0:
            return None
        table = [(0.0, 0.0)] + sorted((1.0 / d, a) for d, a in pts)   # (1/cm, deg)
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
        lines = [f'# Focus calibration, arm_bench {time.strftime("%Y-%m-%d %H:%M")}: the mean '
                 "of each distance's readings.",
                 'model: table',
                 f'min_focus_m: {pts[0][0] / 100:g}' if pts else 'min_focus_m: 0.0',
                 'points:',
                 '  - [.inf, 0.0]'.ljust(28) + '# the infinity stop (where Focus homes)']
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
    def load(cls, path):
        """The saved calibration, or a new one with the default distances if there is no
        file. Raises ValueError for a file it can't read."""
        if not os.path.exists(path):
            return cls()
        cal = cls(distances_cm=())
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

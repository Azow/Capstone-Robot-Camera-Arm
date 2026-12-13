"""The motor test window's "Homing" tab: tune stall homing (D-38, D-36) on the arm.

Runs the firmware's own HOME sequence with TRACE (every StallGuard reading comes back) or a
bench SGSCAN, plots the readings against the distance to where each pass stopped, and
suggests `homing:` values for arm.yaml. The boxes start at arm.yaml's values; change them to
try others (they go to the board with the run, arm.yaml is untouched), then copy what works
into arm.yaml by hand. See homing_tune.py for the analysis.
"""

import math

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QDoubleValidator, QPainter, QPen
from python_qt_binding.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget,
)

from arm_bridge import protocol as p

from arm_bench import homing_tune
from arm_bench.bench import steps_to_display, unit

HELP = ('Power the joint (it can start anywhere, even against its stop), then Home (trace): '
        'the firmware\'s real sequence, with every StallGuard reading plotted. Each pass '
        'lines up at its stopping point (0); a good tune drops sharply right before 0, well '
        'under the dashed threshold, and the touches land on top of each other. Scans move '
        'without homing, to see the free-running reading. Auto sgt (TMC5160) finds an sgt '
        'with a free-running reading of 300..500. Try values in the boxes; copy what works '
        'into arm.yaml. Scans and Auto sgt need the bench build (BENCH_TESTS 1).')
# arm.yaml key, label, int?
FIELDS = (('speed', 'speed', False), ('fast_speed', 'fast_speed', False),
          ('accel', 'accel', False), ('retouch', 'retouch', False),
          ('touches', 'touches', True), ('max_spread', 'max_spread', False),
          ('sgt', 'sgt', True), ('current_ma', 'current_ma', True),
          ('drop', 'drop', False), ('filter', 'filter', True),
          ('confirm', 'confirm', True), ('learn', 'learn', True))
PASS_COLORS = (QColor(150, 150, 150), QColor(40, 110, 200), QColor(220, 120, 30),
               QColor(50, 160, 80), QColor(170, 60, 170), QColor(200, 40, 40))
SCAN_COLOR = QColor(40, 110, 200)


class HomingPlot(QWidget):
    """StallGuard reading against the distance to each pass's stopping point."""

    def __init__(self):
        super().__init__()
        self.runs = []
        self.joint = None
        self.zoom = None          # x range to show (display units), or None for all
        self.setMinimumHeight(240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_data(self, runs, joint, zoom):
        self.runs, self.joint, self.zoom = runs, joint, zoom
        self.update()

    def _curves(self, run):
        """[(pass number, [(x display, reading)], [(x, base)], [(x, thr)])]."""
        out = []
        to_x = (lambda s: steps_to_display(self.joint, s)) if self.joint else float
        for n in sorted(run.passes):
            ps = run.passes[n]
            if run.kind == 'scan':
                start = ps.samples[0][0] if ps.samples else 0
                pts = [(to_x((pos - start) * run.direction), min(r))
                       for pos, r, _, _ in ps.samples]
                out.append((n, pts, [], []))
                continue
            end = ps.touch if ps.touch is not None else (ps.samples[-1][0] if ps.samples
                                                         else 0)
            pts, base, thr = [], [], []
            for pos, r, b, t in ps.samples:
                x = to_x((pos - end) * run.direction)
                pts.append((x, min(r)))
                if b >= 0:
                    base.append((x, b))
                    thr.append((x, t))
            out.append((n, pts, base, thr))
        return out

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        pal = self.palette()
        painter.fillRect(self.rect(), pal.base())
        text = pal.text().color()
        grid = QColor(text)
        grid.setAlpha(50)
        left, top, right, bottom = 46, 24, 12, 30
        area = QRectF(left, top, self.width() - left - right, self.height() - top - bottom)
        if area.width() < 20 or area.height() < 20:
            return
        drawn = [(run, self._curves(run)) for run in self.runs]
        points = [pt for _, curves in drawn for _, pts, _, _ in curves for pt in pts]
        if not points:
            painter.setPen(text)
            painter.drawText(area, Qt.AlignCenter, 'Home (trace) or scan to see StallGuard')
            return
        current = self.runs[-1]
        if self.zoom:
            x_lo, x_hi = self.zoom
        else:
            x_lo = min(x for x, _ in points)
            x_hi = max(max(x for x, _ in points), 0.0)
            pad = 0.03 * (x_hi - x_lo or 1.0)
            x_lo, x_hi = x_lo - pad, x_hi + pad
        y_top = max([sg for _, sg in points] + [100])
        y_top = 50 * (int(y_top * 1.1) // 50 + 1)

        def point(x, sg):
            return QPointF(area.left() + area.width() * (x - x_lo) / (x_hi - x_lo),
                           area.bottom() - area.height() * sg / y_top)

        painter.setClipRect(self.rect())
        for i in range(6):
            sg = y_top * i / 5
            y = point(x_lo, sg).y()
            painter.setPen(QPen(grid, 1))
            painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))
            painter.setPen(text)
            painter.drawText(QRectF(0, y - 8, left - 6, 16), Qt.AlignRight | Qt.AlignVCenter,
                             f'{sg:.0f}')
        u = unit(self.joint) if self.joint else 'steps'
        for i in range(6):
            x = x_lo + (x_hi - x_lo) * i / 5
            px = point(x, 0).x()
            painter.drawText(QRectF(px - 40, area.bottom() + 4, 80, 16), Qt.AlignCenter,
                             f'{x:.1f}')
        axis = ('distance to where each pass stopped' if current.kind == 'home'
                else 'distance moved')
        painter.drawText(QRectF(left, 2, area.width(), 18), Qt.AlignLeft,
                         f'StallGuard reading vs {axis} ({u}); dashed: baseline and threshold')
        if current.kind == 'home' and x_lo < 0 < x_hi:
            painter.setPen(QPen(text, 1, Qt.DotLine))
            x0 = point(0, 0).x()
            painter.drawLine(QPointF(x0, area.top()), QPointF(x0, area.bottom()))
        painter.setClipRect(area)
        for run, curves in drawn:
            faded = run is not current
            for n, pts, base, thr in curves:
                color = QColor(SCAN_COLOR if run.kind == 'scan'
                               else PASS_COLORS[min(n, len(PASS_COLORS) - 1)])
                if faded:
                    color.setAlpha(55)
                width = 1.0 if (faded or n == 0) and run.kind == 'home' else 1.8
                painter.setPen(QPen(color, width))
                qpts = [point(x, sg) for x, sg in pts]
                for a, b in zip(qpts, qpts[1:]):
                    painter.drawLine(a, b)
                if faded:
                    continue
                for line in (base, thr):
                    painter.setPen(QPen(color, 1, Qt.DashLine))
                    qline = [point(x, v) for x, v in line]
                    for a, b in zip(qline, qline[1:]):
                        painter.drawLine(a, b)


def _number_box(width=72):
    box = QLineEdit()
    box.setValidator(QDoubleValidator(-1e6, 1e6, 6))
    box.setMaximumWidth(width)
    return box


def _yaml_number(value):
    return f'{value:g}'


class HomingPanel(QWidget):

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.bench = window.bench
        # StallGuard tuning: stall joints only (gate joints, D-40, have nothing to tune here).
        self.joints = [i for i, j in enumerate(self.bench.arm_config.joints)
                       if j.homing and j.homing.method == 'stall']
        self._shown = None        # (run, finished) last summarized
        self._listed = None       # bench.homing_joints() as last shown
        self._sgt_seen = None     # the Auto sgt result already put in the box

        layout = QHBoxLayout(self)
        left = QVBoxLayout()
        help_label = QLabel(HELP)
        help_label.setWordWrap(True)
        help_label.setStyleSheet('color: gray')
        left.addWidget(help_label)
        left.addWidget(self._build_joint())
        left.addWidget(self._build_actions())
        left.addWidget(self._build_settings())
        left.addStretch()
        holder = QWidget()
        holder.setLayout(left)
        scroll = QScrollArea()
        scroll.setWidget(holder)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(540)
        holder.setMaximumWidth(520)
        layout.addWidget(scroll)

        right = QVBoxLayout()
        self.summary = QLabel('')
        self.summary.setWordWrap(True)
        self.summary.setTextFormat(Qt.RichText)
        right.addWidget(self.summary)
        self.plot = HomingPlot()
        right.addWidget(self.plot, 3)
        options = QHBoxLayout()
        self.overlay = QCheckBox('Overlay earlier runs')
        self.overlay.setChecked(True)
        self.zoom = QCheckBox('Zoom to the stop')
        self.zoom.setToolTip('Show the last 15 % of retouch before the stopping point')
        options.addWidget(self.overlay)
        options.addWidget(self.zoom)
        options.addStretch()
        right.addLayout(options)
        right.addWidget(QLabel('Suggested for arm.yaml (copy in by hand):'))
        self.suggestions = QPlainTextEdit()
        self.suggestions.setReadOnly(True)
        self.suggestions.setMaximumHeight(150)
        right.addWidget(self.suggestions, 1)
        row = QHBoxLayout()
        self.copy = QPushButton('Copy')
        self.copy.clicked.connect(
            lambda: QApplication.clipboard().setText(self.suggestions.toPlainText()))
        self.use = QPushButton('Put the suggestions in the boxes')
        self.use.setToolTip('Try them on the next run (arm.yaml is untouched)')
        self.use.clicked.connect(self._use_suggestions)
        row.addWidget(self.copy)
        row.addWidget(self.use)
        row.addStretch()
        right.addLayout(row)
        layout.addLayout(right, 1)
        self._changes = {}
        self._fill_from_yaml()

    # ----- layout ------------------------------------------------------------

    def _build_joint(self):
        box = QGroupBox('Joint')
        grid = QGridLayout(box)
        self.joint_box = QComboBox()
        for i in self.joints:
            j = self.bench.arm_config.joints[i]
            self.joint_box.addItem(f'{j.urdf_name} ({j.drivers[0].type}, homes '
                                   f'{"+" if j.homing.direction > 0 else "-"})')
        self.joint_box.currentIndexChanged.connect(self._joint_changed)
        self.power_only = QPushButton('Power only this')
        self.power_only.clicked.connect(
            lambda: self.window._apply_power({self.joint_index}))
        self.position = QLabel('-')
        self.note = QLabel('')
        self.note.setWordWrap(True)
        grid.addWidget(QLabel('Joint'), 0, 0)
        grid.addWidget(self.joint_box, 0, 1)
        grid.addWidget(self.power_only, 0, 2)
        grid.addWidget(QLabel('Position'), 1, 0)
        grid.addWidget(self.position, 1, 1, 1, 2)
        grid.addWidget(self.note, 2, 0, 1, 3)
        return box

    def _build_settings(self):
        box = QGroupBox('homing: values (arm.yaml units)')
        box.setToolTip('m or rad, m/s or rad/s, mA; drop is a fraction of the baseline')
        grid = QGridLayout(box)
        self.boxes = {}
        for k, (key, label, _) in enumerate(FIELDS):
            edit = _number_box()
            edit.textChanged.connect(self._mark_changed)
            self.boxes[key] = edit
            r, c = divmod(k, 2)
            grid.addWidget(QLabel(label), r, 2 * c)
            grid.addWidget(edit, r, 2 * c + 1)
        self.blind = QLabel('')
        self.blind.setWordWrap(True)
        self.reset = QPushButton('Reset to arm.yaml')
        self.reset.setToolTip('Refill the boxes from arm.yaml and send its values to the board')
        self.reset.clicked.connect(self._reset)
        rows = (len(FIELDS) + 1) // 2
        grid.addWidget(self.blind, rows, 0, 1, 4)
        grid.addWidget(self.reset, rows + 1, 0, 1, 2)
        return box

    def _build_actions(self):
        box = QGroupBox('Run')
        grid = QGridLayout(box)
        self.home = QPushButton('Home (trace)')
        self.home.setMinimumHeight(36)
        self.home.clicked.connect(self._home)
        self.distance = _number_box()
        self.distance_unit = QLabel('')
        self.scan_toward = QPushButton('Scan toward the stop')
        self.scan_toward.setToolTip('Stops at a stall (0 on a TMC5160, DIAG on a TMC2209)')
        self.scan_toward.clicked.connect(lambda: self._scan(+1))
        self.scan_away = QPushButton('Scan away from it')
        self.scan_away.clicked.connect(lambda: self._scan(-1))
        self.auto_sgt = QPushButton('Auto sgt')
        self.auto_sgt.setToolTip('Binary search over sgt: scans away and back by the distance '
                                 'above at each try, ending where it started (TMC5160 only)')
        self.auto_sgt.clicked.connect(self._auto_sgt)
        grid.addWidget(self.home, 0, 0, 1, 3)
        grid.addWidget(QLabel('Scan distance'), 1, 0)
        grid.addWidget(self.distance, 1, 1)
        grid.addWidget(self.distance_unit, 1, 2)
        grid.addWidget(self.scan_toward, 2, 0)
        grid.addWidget(self.scan_away, 2, 1)
        grid.addWidget(self.auto_sgt, 2, 2)
        return box

    # ----- values ------------------------------------------------------------

    @property
    def joint_index(self):
        return self.joints[max(0, self.joint_box.currentIndex())]

    @property
    def joint(self):
        return self.bench.arm_config.joints[self.joint_index]

    def _fill_from_yaml(self):
        h = self.joint.homing
        for key, _, _ in FIELDS:
            self.boxes[key].setText(_yaml_number(getattr(h, key)))
        self.distance_unit.setText(unit(self.joint))
        two_retouch = 2 * h.retouch * abs(self.joint.steps_per_unit)
        self.distance.setText(f'{steps_to_display(self.joint, two_retouch):.1f}')
        self._mark_changed()

    def _overrides(self):
        """The boxes as {key: value}, only where they differ from arm.yaml. Raises
        ValueError on an empty box."""
        h = self.joint.homing
        out = {}
        for key, label, is_int in FIELDS:
            text = self.boxes[key].text().strip()
            try:
                value = int(float(text)) if is_int else float(text)
            except ValueError:
                raise ValueError(f'{label}: enter a number')
            if value != getattr(h, key):
                out[key] = value
        return out

    def _mark_changed(self):
        h = self.joint.homing
        for key, _, is_int in FIELDS:
            box = self.boxes[key]
            try:
                same = float(box.text()) == getattr(h, key)
            except ValueError:
                same = False
            box.setStyleSheet('' if same else 'background: #fff3c4')
        try:
            tuned = self.bench.tuned_joint(self.joint_index, self._overrides())
            h = tuned.homing
            u = unit(tuned)
            spu = abs(tuned.steps_per_unit)

            def shown(value):
                return f'{steps_to_display(tuned, value * spu):.1f}'
            self.blind.setText(
                f'Blind distance at speed: {shown(tuned.blind_distance(h.speed))} {u} '
                f'(retouch {shown(h.retouch)}); at fast_speed '
                f'{shown(tuned.blind_distance(h.fast_speed))} {u}.')
            self.blind.setStyleSheet('color: gray')
        except ValueError as e:
            self.blind.setText(str(e))
            self.blind.setStyleSheet('color: #c00')

    def _distance_steps(self):
        try:
            value = float(self.distance.text())
        except ValueError:
            raise ValueError('Scan distance: enter a number')
        value = value / 1000.0 if unit(self.joint) == 'mm' else math.radians(value)
        steps = round(abs(value * self.joint.steps_per_unit))
        if steps <= 0:
            raise ValueError('Scan distance must be above 0')
        return steps

    # ----- actions -----------------------------------------------------------

    def _joint_changed(self):
        self._fill_from_yaml()
        self._shown = None
        self.window._follow_selection()

    def _reset(self):
        self._fill_from_yaml()
        if self.bench.connected:
            self.window._report(*self.bench.reset_homing(self.joint_index))

    def _home(self):
        try:
            overrides = self._overrides()
        except ValueError as e:
            self.window._log(str(e))
            return
        self.window._report(*self.bench.home_trace(self.joint_index, overrides))

    def _scan(self, toward):
        try:
            overrides = self._overrides()
            steps = self._distance_steps()
        except ValueError as e:
            self.window._log(str(e))
            return
        steps *= toward * self.joint.homing.direction
        self.window._report(*self.bench.sg_scan(self.joint_index, steps, overrides))

    def _auto_sgt(self):
        try:
            overrides = self._overrides()
            steps = self._distance_steps()
        except ValueError as e:
            self.window._log(str(e))
            return
        self.window._report(*self.bench.start_auto_sgt(self.joint_index, steps, overrides))

    def _use_suggestions(self):
        for key, value in self._changes.items():
            if key in self.boxes:
                self.boxes[key].setText(_yaml_number(value))

    # ----- updates -----------------------------------------------------------

    def _summary(self, run):
        r = run.result
        if r is None:
            n = len(run.passes)
            return f'Running… pass {max(run.passes) if n else 0}'
        v = r.values
        if r.name == p.HOMED:
            spread = run.touch_spread()
            spread_text = (f'; touches within {steps_to_display(self.joint, spread):.2f} '
                           f'{unit(self.joint)} ({v.get("touches")} steps from the median)'
                           if spread is not None else '')
            hard = run.hard_touches()
            return (f'<b style="color:#2a7">Homed</b> after a search of '
                    f'{steps_to_display(self.joint, int(v.get("searched", 0))):.1f} '
                    f'{unit(self.joint)}{spread_text}. Baseline {v.get("base")} ± '
                    f'{v.get("noise")}' + (f'; <b style="color:#c80">{hard} caught by the '
                                           'backstop</b>' if hard else '') + '.')
        if r.name == p.EVENT_FAULT:
            return (f'<b style="color:#c00">Failed: {v.get("reason", v.get("code"))}</b> '
                    f'in pass {v.get("pass", "?")} (baseline {v.get("base", "?")}). '
                    'Clear the fault (the Arm\'s Enable) before the next run.')
        if r.name == p.SCANNED:
            base, noise = run.free_level()
            level = f'free-running {base:.0f} ± {noise:.0f}' if base is not None else ''
            return (f'Scan: moved {steps_to_display(self.joint, int(v.get("moved", 0))):.1f} '
                    f'{unit(self.joint)}' + ('; <b>stalled</b>' if v.get('hard') == '1'
                                             else '') + f'. {level}')
        return 'Stopped'

    def _suggest(self, run):
        kind = self.joint.drivers[0].type
        changes, notes = homing_tune.suggest(self.joint, kind, run)
        self._changes = changes
        lines = homing_tune.yaml_lines(self.joint, changes) or ['(no changes)']
        self.suggestions.setPlainText('\n'.join(lines + [''] + [f'# {n}' for n in notes]))

    def tick(self):
        b = self.bench
        connected = b.connected
        listed = tuple(b.homing_joints()) if connected else None
        steps = b.steps
        i = self.joint_index
        if steps is None:
            self.position.setText('-')
        else:
            known = b.board.get('found', '').split(',')
            found = len(known) > i and known[i] == '1'
            self.position.setText(f'{steps_to_display(self.joint, steps[i]):.2f} '
                                  f'{unit(self.joint)} ({steps[i]} steps)'
                                  + (' · homed' if found else ''))
        if listed != self._listed:
            self._listed = listed
            missing = [b.arm_config.joints[k].name for k in self.joints
                       if listed is not None and k not in listed]
            self.note.setText('<span style="color:#c00">This firmware can\'t home '
                              f'{", ".join(missing)}</span>' if missing else '')
        idle = connected and not b.moving
        on = connected and b.joint_on(i)
        can = idle and on and listed is not None and i in listed
        self.home.setEnabled(can)
        bench_build = connected and b.per_joint_power
        for widget in (self.scan_toward, self.scan_away):
            widget.setEnabled(can and bench_build)
        self.auto_sgt.setEnabled(can and bench_build
                                 and self.joint.drivers[0].type == 'TMC5160')
        self.power_only.setEnabled(idle and connected and b.per_joint_power)
        self.joint_box.setEnabled(not b.moving)
        self.reset.setEnabled(not b.moving)
        if b.sgt_search is not None:
            self.auto_sgt.setText(f'Auto sgt… trying {b.sgt_search.sgt}')
        else:
            self.auto_sgt.setText('Auto sgt')
        runs = [r for r in b.tune_runs if r.joint == self.joint.name]
        if not self.overlay.isChecked():
            runs = runs[-1:]
        if runs:
            # Only runs of the same kind share an x axis.
            runs = [r for r in runs if r.kind == runs[-1].kind]
        zoom = None
        if self.zoom.isChecked() and runs and runs[-1].kind == 'home':
            retouch = steps_to_display(self.joint, self.joint.homing.retouch
                                       * abs(self.joint.steps_per_unit))
            zoom = (-0.15 * retouch, 0.03 * retouch)
        self.plot.set_data(runs, self.joint, zoom)
        run = b.tune_run
        if run is not None and run.joint == self.joint.name:
            state = (run, run.finished, sum(len(ps.samples) for ps in run.passes.values()))
            if state != self._shown:
                self._shown = state
                self.summary.setText(self._summary(run))
                if run.finished and b.sgt_search is None:
                    self._suggest(run)
        if b.sgt_result is not None and b.sgt_result is not self._sgt_seen:
            self._sgt_seen = b.sgt_result
            joint_index, sgt = b.sgt_result
            if joint_index == i and sgt is not None:
                self.boxes['sgt'].setText(str(sgt))

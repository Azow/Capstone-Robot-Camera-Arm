"""The "Home & offset" tab: home one joint, jog it to the origin (the RViz start pose), and
get the homing offset (gate_at / stop_at) to paste into arm.yaml. home_offset.py has the
logic; calibrate.py the math and the YAML.

FOCUS also gets the Focus calibration box: the ring angle that makes a target sharp at each
of several distances, as lens.yaml's table points (focus_cal.py, focus_plot.py).
"""

import math
import os

from python_qt_binding.QtCore import QTimer, Qt
from python_qt_binding.QtGui import QFont
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QApplication, QComboBox, QDoubleSpinBox, QFrame, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QPlainTextEdit, QPushButton, QScrollArea, QSpinBox,
    QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from arm_bench import calibrate, turn_scan
from arm_bench.bench import MAX_TEST_RATE, steps_to_display
from arm_bench.endstop_plot import EndstopPlot
from arm_bench.endstop_trace import ENDSTOPS_PERIOD_S, SOURCE_STATUS, WINDOW_S, EndstopTrace
from arm_bench.focus_cal import FocusCalibration
from arm_bench.focus_plot import FocusPlot
from arm_bench.home_offset import DOUBLE_HOME, HomeOffset

ROTARY_STEPS = (0.1, 1.0, 5.0, 15.0, 45.0)   # deg
LINEAR_STEPS = (0.1, 1.0, 5.0, 20.0, 50.0)   # mm
FOCUS_STEPS = (0.1, 0.5, 1.0, 5.0, 15.0)     # deg: sharp focus needs fine steps
FOCUS_FILE = 'focus_calibration.csv'          # next to results.csv

FOCUS_HELP = ('Home Focus or Set home here at a stop (0, either end). Pick a distance, put a '
              'target that far from the sensor-plane mark, jog until sharp, Record. Then Copy '
              'YAML into lens.yaml.')
FOCUS_TIP = ('Finish every reading moving the same way (e.g. always with +): if you go past '
             "sharp, back off and come in again, so gear backlash doesn't shift the reading.\n"
             'Record again for a repeat: the mean is used, and Spread shows how repeatable it '
             'was.\nCopy YAML gives model: table, min_focus_m and points: paste them over '
             'those keys in\narm_config/config/lens.yaml, rebuild arm_config and restart the '
             'main app.')

HELP = ('1. Pick a joint and power it.  2. Home: it stops just off its stop or gate, the same '
        'place every time.  3. Jog until the joint is in its RViz start pose.  4. Use this as '
        'the origin, Copy, and paste over that key in arm.yaml.  5. Rebuild arm_config '
        '(colcon build --packages-select arm_config) and restart arm_bench (and the main app) '
        'so the board gets the new value, then Home and Go to origin (0) to check it.  '
        'Nothing here writes arm.yaml.  Esc stops.')

NOTES = {
    'THETA': 'Homes clockwise (from the top) to its gate.',
    'YAW': 'Homes clockwise (from the top) to its gate.',
    'PITCH': 'Homes CAMERA BACK (camera tilts up, past straight up) into its stop by stall, '
             'then 3 touches. The offset also moves max (where homing ends).',
    'Z': 'Homes UP into its top stop: then jog DOWN to the origin.',
    'R': 'Homes in, to fully retracted. The stall is the origin (stop_at 0): set an offset '
         'only if the start pose is somewhere else.',
    'FOCUS': 'Homes into a lens stop (on the arm: close focus). The stall is the origin '
             '(stop_at 0): set an offset only if the start pose is somewhere else.',
}


def _mono(widget):
    font = QFont('monospace')
    font.setStyleHint(QFont.Monospace)
    widget.setFont(font)
    return widget


def _show(joint, value):
    """Joint units -> text in mm or deg."""
    if joint.unit == 'm':
        return f'{value * 1000:.2f} mm'
    return f'{math.degrees(value):.2f} deg'


class HomeOffsetPanel(QWidget):

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.bench = window.bench
        self.ho = HomeOffset(self.bench, window.calibrate_panel.cal)
        self._shown = None

        # In a scroll area: with Focus's calibration box the page can be taller than the
        # window, and then it scrolls instead of squeezing the boxes into each other.
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        content = QWidget()
        scroll.setWidget(content)
        outer.addWidget(scroll)
        page = QVBoxLayout(content)
        help_label = QLabel(HELP)
        help_label.setWordWrap(True)
        help_label.setStyleSheet('color: gray')
        page.addWidget(help_label)
        middle = QHBoxLayout()
        page.addLayout(middle, 1)

        # Left: joint, Home, jog.
        left = QVBoxLayout()
        box = QGroupBox('Joint')
        grid = QGridLayout(box)
        self.joint_box = QComboBox()
        for i, j in enumerate(self.bench.arm_config.joints):
            if j.homing is not None:
                self.joint_box.addItem(f'{j.urdf_name} ({j.name}, {j.homing.method})', i)
        self.joint_box.currentIndexChanged.connect(self._joint_changed)
        self.home_button = QPushButton('Home')
        self.home_button.clicked.connect(self._home)
        self.stop_button = QPushButton('Stop (Esc)')
        self.stop_button.clicked.connect(window.stop)
        self.double_button = QPushButton('Double home (both stops)')
        self.double_button.setToolTip('Testing: Home into the homing stop, then into the stop '
                                      'at the other end (Z: drives down until it stalls, bench '
                                      'build; Focus: a second home the other way, with touches), '
                                      'and show both stops and the travel between them.')
        self.double_button.clicked.connect(self._double_home)
        self.bounds = _mono(QLabel(''))
        self.bounds.setWordWrap(True)
        self.turns_button = QPushButton('Turn scan')
        self.turns_button.setToolTip(
            'A fast clockwise pass finds the gate, then the turns below alternate '
            'counterclockwise, clockwise, ...: each fast (2x the homing speed) round the turn '
            'and at the homing speed for 10 deg either side of the gate (edge to the same edge '
            'a turn on). Then fast back to the start. Needs stops= in STATUS (current bench '
            'firmware). Gives steps_per_unit. Esc stops.')
        self.turns_button.clicked.connect(self._turns)
        self.turns_count = QSpinBox()
        self.turns_count.setRange(1, turn_scan.MAX_TURNS)
        self.turns_count.setValue(turn_scan.SLOW_TURNS)
        self.turns_count.setSuffix(' measured turn(s)')
        self.turns_text = QLabel('')
        self.turns_text.setWordWrap(True)
        self.turns_text.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.turns_copy = QPushButton('Copy YAML')
        self.turns_copy.setToolTip('Copy the steps_per_unit line: paste it over that key in '
                                   'arm.yaml, then find gate_at again (it is in rad)')
        self.turns_copy.clicked.connect(self._copy_turns)
        self.note = QLabel('')
        self.note.setWordWrap(True)
        self.note.setStyleSheet('color: gray')
        self.status = QLabel('')
        self.status.setWordWrap(True)
        grid.addWidget(self.joint_box, 0, 0, 1, 2)
        grid.addWidget(self.home_button, 1, 0)
        grid.addWidget(self.stop_button, 1, 1)
        grid.addWidget(self.double_button, 2, 0, 1, 2)
        grid.addWidget(self.bounds, 3, 0, 1, 2)
        grid.addWidget(self.turns_button, 4, 0)
        grid.addWidget(self.turns_count, 4, 1)
        grid.addWidget(self.turns_text, 5, 0)
        grid.addWidget(self.turns_copy, 5, 1)
        grid.addWidget(self.note, 6, 0, 1, 2)
        grid.addWidget(self.status, 7, 0, 1, 2)
        left.addWidget(box)

        jog = QGroupBox('Jog to the origin')
        grid = QGridLayout(jog)
        self.minus = QPushButton('−')
        self.plus = QPushButton('+')
        for button in (self.minus, self.plus):
            button.setFixedWidth(44)
        self.minus.clicked.connect(lambda: self._jog(-1))
        self.plus.clicked.connect(lambda: self._jog(+1))
        self.jog_step = QComboBox()
        self.go_origin_button = QPushButton('Go to origin (0)')
        self.go_origin_button.setToolTip('Move to 0 as arm.yaml\'s current offset puts it: '
                                         'after pasting a new offset and restarting, Home '
                                         'and then this to check the start pose.')
        self.go_origin_button.clicked.connect(self._go_origin)
        grid.addWidget(self.minus, 0, 0)
        grid.addWidget(self.jog_step, 0, 1)
        grid.addWidget(self.plus, 0, 2)
        grid.addWidget(self.go_origin_button, 1, 0, 1, 3)
        left.addWidget(jog)
        left.addStretch()
        middle.addLayout(left)

        # Right: the readout and the YAML.
        right = QWidget()
        grid = QGridLayout(right)
        self.position = _mono(QLabel('-'))
        self.live = _mono(QLabel('-'))
        self.live.setWordWrap(True)
        self.use_button = QPushButton('Use this as the origin')
        self.use_button.clicked.connect(self._use)
        self.forget_button = QPushButton('Forget')
        self.forget_button.clicked.connect(self._forget)
        self.snippet = _mono(QPlainTextEdit())
        self.snippet.setReadOnly(True)
        self.snippet.setPlaceholderText('Jog to the origin, then Use this as the origin: the '
                                        'arm.yaml line appears here.')
        self.copy_button = QPushButton('Copy')
        self.copy_button.setToolTip('Copy the YAML: paste it over that key in arm.yaml '
                                    'yourself (nothing is written for you)')
        self.copy_button.clicked.connect(self._copy)
        self.check = QLabel('')
        self.check.setWordWrap(True)
        restart = QLabel('After pasting: colcon build --packages-select arm_config, then '
                         'restart arm_bench (and the main app) so the board gets the new '
                         'value. Then Home and Go to origin (0) to check.')
        restart.setWordWrap(True)
        restart.setStyleSheet('color: gray')
        grid.addWidget(QLabel('Board reads'), 0, 0)
        grid.addWidget(self.position, 0, 1, 1, 2)
        grid.addWidget(QLabel('If this is the origin'), 1, 0)
        grid.addWidget(self.live, 1, 1, 1, 2)
        grid.addWidget(self.use_button, 2, 0, 1, 2)
        grid.addWidget(self.forget_button, 2, 2)
        grid.addWidget(self.snippet, 3, 0, 1, 3)
        row = QHBoxLayout()
        row.addWidget(self.copy_button)
        row.addWidget(self.check, 1)
        grid.addLayout(row, 4, 0, 1, 3)
        grid.addWidget(restart, 5, 0, 1, 3)
        grid.setRowStretch(3, 1)
        # Offset, and for FOCUS the Focus calibration (added below), side by side as tabs.
        self.right_tabs = QTabWidget()
        self.right_tabs.addTab(right, 'Offset')
        middle.addWidget(self.right_tabs, 1)

        # Bottom, gate joints only: every endstop pin over time (polarity, trips).
        self.trace = EndstopTrace(self.bench)
        self.stops_box = QGroupBox(f'Endstops, last {WINDOW_S:g} s (gate polarity)')
        box_layout = QVBoxLayout(self.stops_box)
        row = QHBoxLayout()
        self.stops_source = QLabel('')
        self.stops_source.setWordWrap(True)
        self.stops_source.setStyleSheet('color: gray')
        clear = QPushButton('Clear')
        clear.clicked.connect(self.trace.clear)
        row.addWidget(self.stops_source, 1)
        row.addWidget(clear)
        box_layout.addLayout(row)
        self.stops_plot = EndstopPlot(self.bench.arm_config.joints)
        box_layout.addWidget(self.stops_plot)
        page.addWidget(self.stops_box)
        self.right_tabs.addTab(self._build_focus_box(), 'Focus calibration')

        self._joint_changed()

    def _build_focus_box(self):
        """FOCUS only: record the ring angle at known distances (focus_cal.py)."""
        folder = os.path.dirname(os.path.abspath(self.bench.results_path))
        self.focus_path = os.path.join(folder, FOCUS_FILE)
        # Logged once the window is built (its console comes after this tab).
        notes = []
        lens = self.bench.arm_config.lens or {}
        throw = float(lens['throw_deg']) if 'throw_deg' in lens else None   # Focus's range
        try:
            self.focus_cal = FocusCalibration.load(self.focus_path, throw)
            loaded = os.path.exists(self.focus_path)
        except ValueError as e:
            notes.append(f'Focus calibration: {e}; starting a new one')
            self.focus_cal = FocusCalibration(throw_deg=throw)
            loaded = False

        self.focus_box = QWidget()
        outer = QVBoxLayout(self.focus_box)
        help_label = QLabel(FOCUS_HELP + '  (more: hover)')
        help_label.setWordWrap(True)
        help_label.setStyleSheet('color: gray')
        help_label.setToolTip(FOCUS_TIP)
        outer.addWidget(help_label)
        row = QHBoxLayout()
        outer.addLayout(row, 1)
        left = QVBoxLayout()

        self.focus_table = QTableWidget(0, 4)
        self.focus_table.setHorizontalHeaderLabels(['Distance', 'Angle', 'Readings', 'Spread'])
        self.focus_table.horizontalHeaderItem(1).setToolTip('Mean of the readings, deg from '
                                                            'home (0)')
        self.focus_table.verticalHeader().setVisible(False)
        self.focus_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.focus_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.focus_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.focus_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.focus_table.setMinimumHeight(150)    # about four rows; it scrolls for the rest
        self.focus_table.itemSelectionChanged.connect(self._focus_plot_update)
        left.addWidget(self.focus_table, 1)

        buttons = QHBoxLayout()
        self.focus_record = QPushButton('Record')
        self.focus_record.setToolTip('Keep the ring angle now for the picked distance')
        self.focus_record.clicked.connect(self._focus_record)
        self.focus_undo = QPushButton('Undo last')
        self.focus_undo.clicked.connect(lambda: self._focus_edit(self.focus_cal.undo))
        self.focus_clear = QPushButton('Clear')
        self.focus_clear.setToolTip('Drop every reading of the picked distance')
        self.focus_clear.clicked.connect(lambda: self._focus_edit(self.focus_cal.clear))
        self.focus_remove = QPushButton('Remove')
        self.focus_remove.setToolTip('Remove the picked distance (and its readings)')
        self.focus_remove.clicked.connect(
            lambda: self._focus_edit(self.focus_cal.remove_distance))
        for button in (self.focus_record, self.focus_undo, self.focus_clear,
                       self.focus_remove):
            buttons.addWidget(button)
        left.addLayout(buttons)

        add = QHBoxLayout()
        self.focus_new = QDoubleSpinBox()
        self.focus_new.setRange(1.0, 10000.0)
        self.focus_new.setDecimals(1)
        self.focus_new.setValue(70.0)
        self.focus_new.setSuffix(' cm')
        add_button = QPushButton('Add distance')
        add_button.clicked.connect(self._focus_add)
        self.focus_copy = QPushButton('Copy YAML')
        self.focus_copy.setToolTip('Copy the lens.yaml lines (model: table, min_focus_m, '
                                   'points): paste them over those keys yourself')
        self.focus_copy.clicked.connect(self._focus_copy)
        add.addWidget(self.focus_new)
        add.addWidget(add_button)
        add.addStretch()
        add.addWidget(self.focus_copy)
        left.addLayout(add)

        self.focus_now = _mono(QLabel('-'))
        self.focus_check = QLabel('')
        self.focus_check.setWordWrap(True)
        notes.append(f'Focus calibration: readings {"loaded from" if loaded else "go to"} '
                     f'{self.focus_path} (saved after every change)')
        QTimer.singleShot(0, lambda: [self.window._log(n) for n in notes])
        row.addLayout(left, 2)

        right = QVBoxLayout()
        self.focus_plot = FocusPlot()
        right.addWidget(self.focus_plot, 1)
        right.addWidget(self._build_focus_jog())
        status = QHBoxLayout()
        status.addWidget(self.focus_now)
        status.addStretch()
        status.addWidget(self.focus_check)
        right.addLayout(status)
        row.addLayout(right, 3)
        self._focus_refresh()
        if self.focus_table.rowCount():
            self.focus_table.selectRow(0)
        return self.focus_box

    def _build_focus_jog(self):
        """Jog like the Speed / accel test page: a step, and the speed and acceleration to
        move it at (defaults: the bench's, a quarter of arm.yaml's limits)."""
        box = QWidget()          # no frame: the tab is short on height
        grid = QGridLayout(box)
        grid.setContentsMargins(0, 4, 0, 0)
        self.focus_minus = QPushButton('−')
        self.focus_plus = QPushButton('+')
        for button in (self.focus_minus, self.focus_plus):
            button.setFixedWidth(44)
        self.focus_minus.setToolTip('Smaller angle (back toward home, 0)')
        self.focus_plus.setToolTip('Larger angle (away from home, 0)')
        self.focus_minus.clicked.connect(lambda: self._focus_jog(-1))
        self.focus_plus.clicked.connect(lambda: self._focus_jog(+1))
        self.focus_step = QComboBox()
        for value in FOCUS_STEPS:
            self.focus_step.addItem(f'{value:g} deg', value)
        self.focus_step.setCurrentIndex(2)
        self.focus_speed = QDoubleSpinBox()
        self.focus_accel = QDoubleSpinBox()
        for spin, suffix in ((self.focus_speed, ' deg/s'), (self.focus_accel, ' deg/s²')):
            spin.setDecimals(1)
            spin.setRange(0.1, 1e6)
            spin.setSuffix(suffix)
            spin.setMinimumWidth(135)
        i = next((k for k, j in enumerate(self.bench.arm_config.joints) if j.kind == 'focus'),
                 None)
        if i is not None:
            speed, accel = self.bench.jog_defaults(i)
            j = self.bench.arm_config.joints[i]
            self.focus_speed.setMaximum(abs(steps_to_display(j, MAX_TEST_RATE)))
            self.focus_speed.setValue(abs(speed))
            self.focus_accel.setValue(abs(accel))
        title = QLabel('<b>Jog</b>')
        grid.addWidget(title, 0, 0)
        grid.addWidget(self.focus_minus, 0, 1)
        grid.addWidget(self.focus_step, 0, 2)
        grid.addWidget(self.focus_plus, 0, 3)
        grid.addWidget(QLabel('Speed'), 0, 4)
        grid.addWidget(self.focus_speed, 0, 5)
        grid.addWidget(QLabel('Accel'), 0, 6)
        grid.addWidget(self.focus_accel, 0, 7)
        self.focus_set_home = QPushButton('Set home here (0)')
        self.focus_set_home.setToolTip(
            'Call where the ring is now 0 without moving or homing, then jog from there.\n'
            'Do it with the ring at one of its stops (the close-focus stop or the infinity '
            "stop),\nthe same one Focus homes to in the main app, so lens.yaml's angles "
            'mean the same there.')
        self.focus_set_home.clicked.connect(
            lambda: self._report(self.ho.set_home_here(self.joint_index)))
        grid.addWidget(self.focus_set_home, 1, 1, 1, 3)
        grid.setColumnStretch(2, 1)
        return box

    # ----- focus calibration ---------------------------------------------------------

    def _focus_jog(self, direction):
        """Move Focus by the step at the speed and acceleration set here."""
        self._report(self.bench.jog(self.joint_index,
                                    direction * self.focus_step.currentData(),
                                    self.focus_speed.value(), self.focus_accel.value()))

    def _focus_picked(self):
        """The picked distance, cm, or None."""
        rows = self.focus_table.selectionModel().selectedRows()
        if not rows:
            return None
        item = self.focus_table.item(rows[0].row(), 0)
        return None if item is None else item.data(Qt.UserRole)

    def _focus_angle(self):
        """The ring angle now, deg, or None (Focus not homed here)."""
        i = self.joint_index
        if self._joint().kind != 'focus':
            return None
        reading = self.ho.reading(i)
        return None if reading is None else math.degrees(reading)

    def _focus_save(self):
        try:
            self.focus_cal.save(self.focus_path)
        except OSError as e:
            self.window._log(f'Focus calibration: could not save {self.focus_path}: {e}')

    def _focus_record(self):
        d = self._focus_picked()
        angle = self._focus_angle()
        if d is None or angle is None:
            return
        self.focus_cal.record(d, angle)
        self._focus_save()
        n = len(self.focus_cal.readings[d])
        self.window._log(f'Focus calibration: {d:g} cm -> {angle:.2f} deg (reading {n})')
        self._focus_refresh(keep=d)

    def _focus_edit(self, action):
        d = self._focus_picked()
        if d is None:
            return
        action(d)
        self._focus_save()
        self._focus_refresh(keep=d)

    def _focus_add(self):
        d = self.focus_cal.add_distance(self.focus_new.value())
        self._focus_save()
        self._focus_refresh(keep=d)

    def _focus_copy(self):
        QApplication.clipboard().setText(self.focus_cal.snippet())
        self.window._log('Focus calibration: lens.yaml points copied')

    def _focus_refresh(self, keep=None):
        """Redraw the table (picking `keep`, else the same row), the check and the plot."""
        cal = self.focus_cal
        if keep is None:
            keep = self._focus_picked()
        table = self.focus_table
        table.blockSignals(True)
        table.setRowCount(len(cal.distances))
        pick = None
        for r, d in enumerate(cal.distances):
            mean, spread = cal.mean(d), cal.spread(d)
            cells = (f'{d:g} cm', '-' if mean is None else f'{mean:.2f}°',
                     str(len(cal.readings[d])), '-' if spread is None else f'{spread:.2f}°')
            for c, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setData(Qt.UserRole, d)
                table.setItem(r, c, item)
            if keep is not None and abs(d - keep) < 1e-9:
                pick = r
        table.blockSignals(False)
        if pick is not None:
            table.selectRow(pick)
        elif table.rowCount():
            table.selectRow(min(table.currentRow(), table.rowCount() - 1)
                            if table.currentRow() >= 0 else 0)
        problems = cal.problems() if cal.points() else []
        self.focus_copy.setEnabled(bool(cal.points()) and not problems)
        if not cal.points():
            self.focus_check.setText('')
        elif problems:
            self.focus_check.setText('<span style="color:#c00">' + '<br>'.join(problems)
                                     + '</span>')
        else:
            self.focus_check.setText('<span style="color:green">Valid lens table</span>')
        self._focus_plot_update()

    def _focus_plot_update(self):
        self.focus_plot.set_data(self.focus_cal, self._focus_picked(), self._focus_angle())

    def _focus_tick(self, on_and_homed):
        angle = self._focus_angle()
        d = self._focus_picked()
        if angle is None:
            self.focus_now.setText('Ring now: - (Home Focus first)')
        else:
            text = f'Ring now: {angle:.2f} deg'
            curve = self.focus_cal.curve(d) if d is not None else None
            if curve is not None and self.focus_cal.points():
                text += f'   (table at {d:g} cm: {curve:.2f} deg)'
            self.focus_now.setText(text)
        has = d is not None
        for button in (self.focus_minus, self.focus_plus):
            button.setEnabled(on_and_homed)
        b = self.bench
        self.focus_set_home.setEnabled(b.connected and b.joint_on(self.joint_index)
                                       and not b.moving and not self.ho.busy)
        self.focus_record.setEnabled(on_and_homed and has and angle is not None)
        readings = has and bool(self.focus_cal.readings.get(d))
        self.focus_undo.setEnabled(readings)
        self.focus_clear.setEnabled(readings)
        self.focus_remove.setEnabled(has)
        if self.focus_plot.now != angle:
            self._focus_plot_update()

    # ----- helpers -------------------------------------------------------------------

    @property
    def joint_index(self):
        data = self.joint_box.currentData()
        return 0 if data is None else data

    def _joint(self):
        return self.bench.arm_config.joints[self.joint_index]

    def _report(self, result):
        ok, message = result
        if not ok:
            self.window._log(f'Home & offset: {message}')
            self.status.setText(f'<span style="color:#c00">{message}</span>')

    def cancel(self):
        self.ho.cancel()

    # ----- buttons -------------------------------------------------------------------

    def _joint_changed(self):
        j = self._joint()
        linear = j.unit == 'm'
        self.jog_step.clear()
        focus = j.kind == 'focus'
        for value in (LINEAR_STEPS if linear else FOCUS_STEPS if focus else ROTARY_STEPS):
            self.jog_step.addItem(f'{value:g} {"mm" if linear else "deg"}', value)
        self.jog_step.setCurrentIndex(2 if focus else 1)
        self.right_tabs.setTabVisible(1, focus)
        self.right_tabs.setCurrentIndex(1 if focus else 0)
        self.note.setText(NOTES.get(j.name, ''))
        self.double_button.setVisible(j.name in DOUBLE_HOME)
        self.stops_box.setVisible(j.homing is not None and j.homing.method == 'gate')
        turn = calibrate.kind(j) == 'turn'
        for widget in (self.turns_button, self.turns_count, self.turns_text, self.turns_copy):
            widget.setVisible(turn)
        self.bounds.setVisible(j.name in DOUBLE_HOME)
        self._shown = None
        if getattr(self.window, 'home_offset_panel', None) is self:   # not while building
            self.window._follow_selection()

    def _home(self):
        self._report(self.ho.home(self.joint_index))

    def _turns(self):
        self._report(self.ho.measure_turns(self.joint_index, self.turns_count.value()))

    def _turns_snippet(self):
        result = self.ho.turn_results.get(self.joint_index)
        return calibrate.snippet(self._joint(), result) if result else ''

    def _copy_turns(self):
        QApplication.clipboard().setText(self._turns_snippet())
        self.window._log('Home & offset: steps_per_unit YAML copied')

    def _double_home(self):
        self._report(self.ho.double_home(self.joint_index))

    def _jog(self, direction):
        self._report(self.ho.jog(self.joint_index, direction * self.jog_step.currentData()))

    def _go_origin(self):
        self._report(self.ho.go_origin(self.joint_index))

    def _use(self):
        self._report(self.ho.freeze(self.joint_index))

    def _forget(self):
        self.ho.unfreeze(self.joint_index)

    def _copy(self):
        QApplication.clipboard().setText(self.snippet.toPlainText())
        self.window._log('Home & offset: YAML copied')

    # ----- updates -------------------------------------------------------------------

    def _tick_stops(self, i):
        if not self.stops_box.isVisible():
            return
        self.trace.tick()
        self.stops_plot.set_data(self.trace.samples, i)
        if self.trace.source == SOURCE_STATUS:
            self.stops_source.setText('Live from STATUS (every poll, also while moving and '
                                      'homing). Shaded = the pin reads blocked by arm.yaml\'s '
                                      'gate_blocked_reads. Put a card in a gate: its lane '
                                      'should flip and shade.')
        elif self.trace.source is None:
            self.stops_source.setText('Not connected')
        else:
            self.stops_source.setText(f'ENDSTOPS every {ENDSTOPS_PERIOD_S:g} s, only while '
                                      'idle (gaps while moving): flash the current bench '
                                      'firmware for a live trace (STATUS stops=). Shaded = '
                                      'blocked by gate_blocked_reads.')

    def tick(self):
        self.ho.tick()
        b = self.bench
        i = self.joint_index
        j = self._joint()
        self._tick_stops(i)
        key = calibrate.offset_key(j)
        homed = i in self.ho.homed
        idle = b.connected and not b.moving and not self.ho.busy \
            and not self.window.calibrate_panel.cal.busy
        on = idle and b.joint_on(i)
        self.joint_box.setEnabled(not self.ho.busy and not b.moving)
        self.home_button.setEnabled(on)
        self.double_button.setEnabled(on)
        self.turns_button.setEnabled(on)
        self.turns_count.setEnabled(on)
        result = self.ho.turn_results.get(i)
        self.turns_copy.setEnabled(bool(result and result.values))
        if result is None:
            self.turns_text.setText('')
        else:
            path = ('steps_per_unit',)
            scan = self.ho.turn_scans.get(i)
            if path in result.values:
                spu = result.values[path]
                change = (abs(spu) / abs(j.steps_per_unit) - 1) * 100
                text = f'steps_per_unit {spu:g} ({change:+.2f}%)'
            else:
                text = '\n'.join(result.warnings)
            if scan is not None:
                text += (f'\nCW {", ".join(map(str, scan.forward)) or "-"}, CCW '
                         f'{", ".join(map(str, scan.backward)) or "-"}')
                if scan.spread is not None:
                    text += f'\nspread {scan.spread} steps'
                if scan.gap is not None:
                    text += f', A to B {_show(j, scan.gap / abs(j.steps_per_unit))}'
            if text != self.turns_text.text():
                self.turns_text.setText(text)
        bounds = self.ho.bounds.get(i)
        self.bounds.setText('' if bounds is None else
                            f'homing stop {_show(j, bounds.top)}\n'
                            f'far stop    {_show(j, bounds.bottom)}\n'
                            f'travel      {_show(j, bounds.travel)}')
        for widget in (self.minus, self.plus, self.go_origin_button):
            widget.setEnabled(on and homed)
        if j.kind == 'focus':
            self._focus_tick(on and homed)
        self.use_button.setEnabled(idle and homed)

        if self.ho.busy:
            self.status.setText(f'<b>{self.ho.message}</b>  (Esc stops)')
        elif self.ho.message:
            color = '#c00' if self.ho.failed else 'green'
            self.status.setText(f'<span style="color:{color}">{self.ho.message}</span>')
        else:
            self.status.setText('')
        if not b.connected:
            self.status.setText('Not connected')
        elif not b.joint_on(i):
            self.status.setText(f'{j.name} is not powered')

        reading = self.ho.reading(i)
        offset = self.ho.offset(i)
        if reading is None:
            self.position.setText('- (Home first)')
            self.live.setText('-')
        else:
            self.position.setText(_show(j, reading))
            self.live.setText(f'{key}: {offset:.5f}   ({_show(j, offset)}; arm.yaml now '
                              f'{j.homing.stop_at:g})')

        result = self.ho.result(i)
        self.forget_button.setEnabled(result is not None)
        self.copy_button.setEnabled(result is not None)
        shown = (i, None if result is None else self.ho.frozen[i])
        if shown == self._shown:
            return
        self._shown = shown
        if result is None:
            self.snippet.setPlainText('')
            self.check.setText('')
            return
        self.snippet.setPlainText(calibrate.snippet(j, result))
        path = b.arm_config.path
        why = calibrate.check(path, j.name, result.values) if path else None
        self.check.setText('<span style="color:green">arm_config accepts this value</span>'
                           if why is None else
                           f'<span style="color:#c00">arm_config: {why}</span><br>'
                           'Change the limits (min / max) in arm.yaml with it, or check '
                           'that the joint is really at the origin.')

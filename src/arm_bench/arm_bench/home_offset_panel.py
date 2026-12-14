"""The "Home & offset" tab: home one joint, jog it to the origin (the RViz start pose), and
get the homing offset (gate_at / stop_at) to paste into arm.yaml. home_offset.py has the
logic; calibrate.py the math and the YAML.
"""

import math

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtGui import QFont
from python_qt_binding.QtWidgets import (
    QApplication, QComboBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QPlainTextEdit,
    QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from arm_bench import calibrate, turn_scan
from arm_bench.endstop_plot import EndstopPlot
from arm_bench.endstop_trace import ENDSTOPS_PERIOD_S, SOURCE_STATUS, WINDOW_S, EndstopTrace
from arm_bench.home_offset import DOUBLE_HOME, HomeOffset

ROTARY_STEPS = (0.1, 1.0, 5.0, 15.0, 45.0)   # deg
LINEAR_STEPS = (0.1, 1.0, 5.0, 20.0, 50.0)   # mm

HELP = ('1. Pick a joint and power it.  2. Home: it stops just off its stop or gate, the same '
        'place every time.  3. Jog until the joint is in its RViz start pose.  4. Use this as '
        'the origin, Copy, and paste over that key in arm.yaml.  5. Rebuild arm_config '
        '(colcon build --packages-select arm_config) and restart arm_bench (and the main app) '
        'so the board gets the new value, then Home and Go to origin (0) to check it.  '
        'Nothing here writes arm.yaml.  Esc stops.')

NOTES = {
    'THETA': 'Homes clockwise (from the top) to its gate.',
    'YAW': 'Homes clockwise (from the top) to its gate.',
    'PITCH': 'Homes FORWARD (camera tilts down, past straight down) into its stop by stall, '
             'then 3 touches. The offset also moves min (where homing ends).',
    'Z': 'Homes UP into its top stop: then jog DOWN to the origin.',
    'R': 'Homes in, to fully retracted. The stall is the origin (stop_at 0): set an offset '
         'only if the start pose is somewhere else.',
    'FOCUS': 'Homes to the lens\'s infinity stop. The stall is the origin (stop_at 0): set an '
             'offset only if the start pose is somewhere else.',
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

        page = QVBoxLayout(self)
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
        right = QGroupBox('Offset')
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
        middle.addWidget(right, 1)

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

        self._joint_changed()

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
        for value in (LINEAR_STEPS if linear else ROTARY_STEPS):
            self.jog_step.addItem(f'{value:g} {"mm" if linear else "deg"}', value)
        self.jog_step.setCurrentIndex(1)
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

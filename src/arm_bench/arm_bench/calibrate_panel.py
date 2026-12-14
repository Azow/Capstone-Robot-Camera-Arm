"""The Speed / accel tab's "Calibrate" box: origin first, then range, for the joint picked in
"Joint and range" (calibrate.py has the steps and the math). It never writes arm.yaml: it
shows the measured keys as YAML to copy and paste over the ones there.
"""

import math

from python_qt_binding.QtGui import QFont
from python_qt_binding.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QPlainTextEdit, QPushButton,
)

from arm_bench import calibrate
from arm_bench.bench import steps_to_display, unit

STEPS = {
    'turn': ('1. Home to the gate.  2. Measure 2 full turns (clockwise until the gate trips '
             'again, then a turn back counterclockwise to unwind the cables; twice).  3. Jog to the origin (the RViz start pose), Set '
             'origin here.  No limits for this joint.'),
    'marks': ('1. Home (Pitch: tilts forward into its stop by stall).  2. Jog to level, Mark '
              'level (0): the origin.  3. Jog to straight down, Mark the second angle.  A stall '
              'also gives the limit on the stop\'s side; the other stays as arm.yaml has it.'),
    'jog': ('1. Drive down into the base.  2. Jog up to the origin (belt just tight, arm just '
            'lifting), Set origin here.  3. Find the top: it homes up, then comes back to the '
            'origin. Jog to adjust and Set origin here again if it is off.  4. Optional: the '
            'measured travel origin -> top.'),
    'stall': ('1. Home: the stall is the origin.  2. Find the far stop (it then comes back).  '
              '3. Optional: the measured travel stop -> stop.  Limits: 5 mm inside each stop.'),
    'focus': ('1. Home: the infinity stop is the origin.  2. Find the far stop (close focus). '
              'steps_per_unit comes from the lens throw; the limits from the lens.'),
}


def _mono(widget):
    font = QFont('monospace')
    font.setStyleHint(QFont.Monospace)
    widget.setFont(font)
    return widget


class CalibratePanel(QGroupBox):

    def __init__(self, window):
        super().__init__('Calibrate: origin, then range')
        self.window = window
        self.bench = window.bench
        self.cal = calibrate.Calibrator(self.bench)
        self._shown = None        # (joint, snippet) last shown

        grid = QGridLayout(self)
        self.steps = QLabel('')
        self.steps.setWordWrap(True)
        self.steps.setStyleSheet('color: gray')
        grid.addWidget(self.steps, 0, 0, 1, 3)

        def button(text, slot, tip=''):
            b = QPushButton(text)
            b.clicked.connect(slot)
            b.setToolTip(tip)
            return b
        self.home_button = button('Home', self._home)
        self.turns_button = button(f'Measure {calibrate.TURNS} full turns', self._turns,
                                   'Each time: clockwise nearly a turn, HOME finds the gate again '
                                   '(the steps between = one turn), then a turn back '
                                   'counterclockwise so the cables unwind')
        self.down_button = button('Drive down into the base', self._far,
                                  'SGSCAN down at the homing speed and current, stopping at '
                                  'the stall (bench firmware)')
        self.origin_button = button('Set origin here', self._origin,
                                    'This is the RViz start pose (0): the board counts from '
                                    'here')
        self.top_button = button('Find the top, then back to origin', self._top,
                                 'HOME (up into the top stop): stop_at; then drives back to '
                                 'the origin so you can check it')
        self.far_button = button('Find the far stop', self._far,
                                 'SGSCAN away from the homing stop until it stalls, then back')
        self.second_button = button('Mark second angle', self._second)
        self.second_angle = QDoubleSpinBox()
        self.second_angle.setRange(-180.0, 180.0)
        self.second_angle.setDecimals(1)
        self.second_angle.setSuffix(' deg')
        self.second_angle.setValue(calibrate.SECOND_ANGLE_DEG)
        self.go_origin_button = button('Go to origin', self._go_origin)
        self.reset_button = button('Forget marks', self._reset)
        self.measured = QDoubleSpinBox()
        self.measured.setRange(0.0, 5000.0)
        self.measured.setDecimals(1)
        self.measured.setSuffix(' mm')
        self.measured.setSpecialValueText('not measured')
        self.measured.valueChanged.connect(self._measured_changed)
        self.measured_label = QLabel('Measured travel')
        self.z_min = QComboBox()
        self.z_min.addItem('min = origin  (DEFAULT, confirm with user)', calibrate.Z_MIN_ORIGIN)
        self.z_min.addItem('min = origin + 5 mm  (home outside limits)', calibrate.Z_MIN_ABOVE)
        self.z_min.currentIndexChanged.connect(self._z_min_changed)
        self.z_min_label = QLabel('Z bottom limit')

        grid.addWidget(self.home_button, 1, 0)
        grid.addWidget(self.turns_button, 1, 1)
        grid.addWidget(self.down_button, 1, 1)
        grid.addWidget(self.far_button, 1, 1)
        grid.addWidget(self.origin_button, 2, 0)
        grid.addWidget(self.top_button, 2, 1)
        grid.addWidget(self.go_origin_button, 2, 2)
        second = QHBoxLayout()
        second.addWidget(self.second_button)
        second.addWidget(self.second_angle)
        grid.addLayout(second, 3, 0, 1, 2)
        grid.addWidget(self.reset_button, 3, 2)
        grid.addWidget(self.measured_label, 4, 0)
        grid.addWidget(self.measured, 4, 1)
        grid.addWidget(self.z_min_label, 5, 0)
        grid.addWidget(self.z_min, 5, 1, 1, 2)

        self.marks = _mono(QLabel(''))
        self.marks.setWordWrap(True)
        grid.addWidget(self.marks, 6, 0, 1, 3)
        self.status = QLabel('')
        self.status.setWordWrap(True)
        grid.addWidget(self.status, 7, 0, 1, 3)
        self.snippet = _mono(QPlainTextEdit())
        self.snippet.setReadOnly(True)
        self.snippet.setPlaceholderText('The measured arm.yaml keys appear here.')
        grid.addWidget(self.snippet, 8, 0, 1, 3)
        row = QHBoxLayout()
        self.copy_button = button('Copy', self._copy, 'Copy the YAML: paste it over these '
                                  'keys in arm.yaml yourself (nothing is written for you)')
        self.check = QLabel('')
        self.check.setWordWrap(True)
        row.addWidget(self.copy_button)
        row.addWidget(self.check, 1)
        grid.addLayout(row, 9, 0, 1, 3)
        grid.setRowStretch(8, 1)

    # ----- helpers -------------------------------------------------------------------

    @property
    def joint_index(self):
        return self.window._joint()

    def _joint(self):
        return self.bench.arm_config.joints[self.joint_index]

    def _report(self, result):
        ok, message = result
        if not ok:
            self.window._log(f'Calibrate: {message}')
            self.status.setText(f'<span style="color:#c00">{message}</span>')

    def cancel(self):
        self.cal.cancel()

    # ----- buttons -------------------------------------------------------------------

    def _home(self):
        self._report(self.cal.home(self.joint_index))

    def _turns(self):
        self._report(self.cal.measure_turns(self.joint_index))

    def _far(self):
        self._report(self.cal.find_far(self.joint_index))

    def _origin(self):
        self._report(self.cal.set_origin(self.joint_index))

    def _top(self):
        self._report(self.cal.find_top(self.joint_index))

    def _second(self):
        self._report(self.cal.mark_second(self.joint_index,
                                          math.radians(self.second_angle.value())))

    def _go_origin(self):
        self._report(self.cal.go_origin(self.joint_index))

    def _reset(self):
        self.cal.reset(self.joint_index)
        self.measured.setValue(0.0)

    def _measured_changed(self, value):
        self.cal.cal(self.joint_index).measured = value / 1000.0 if value > 0 else None

    def _z_min_changed(self):
        self.cal.cal(self.joint_index).z_min = self.z_min.currentData()

    def _copy(self):
        QApplication.clipboard().setText(self.snippet.toPlainText())
        self.window._log('Calibrate: YAML copied')

    # ----- updates -------------------------------------------------------------------

    def tick(self):
        self.cal.tick()
        j = self._joint()
        k = calibrate.kind(j)
        cal = self.cal.cal(self.joint_index)
        self.steps.setText(STEPS.get(k, f'{j.name} has no homing: block: nothing to '
                                        'calibrate here (Set lower here / ranges instead).'))
        shown = {
            self.home_button: k in ('turn', 'marks', 'stall', 'focus'),
            self.turns_button: k == 'turn',
            self.down_button: k == 'jog',
            self.far_button: k in ('stall', 'focus'),
            self.origin_button: k in ('turn', 'marks', 'jog'),
            self.top_button: k == 'jog',
            self.go_origin_button: k is not None,
            self.second_button: k == 'marks',
            self.second_angle: k == 'marks',
            self.reset_button: k is not None,
            self.measured: k in ('jog', 'stall'),
            self.measured_label: k in ('jog', 'stall'),
            self.z_min: k == 'jog',
            self.z_min_label: k == 'jog',
            self.copy_button: k is not None,
        }
        for widget, visible in shown.items():
            widget.setVisible(visible)
        self.home_button.setText('Home to the gate' if j.homing and j.homing.method == 'gate'
                                 else 'Home (stall = origin)')
        self.origin_button.setText('Mark level (0) = origin' if k == 'marks'
                                   else 'Set origin here')
        self.measured_label.setText('Measured origin -> top' if k == 'jog'
                                    else 'Measured stop -> stop')
        want = cal.measured * 1000.0 if cal.measured else 0.0
        if abs(self.measured.value() - want) > 1e-6 and not self.measured.hasFocus():
            self.measured.blockSignals(True)
            self.measured.setValue(want)
            self.measured.blockSignals(False)
        index = self.z_min.findData(cal.z_min)
        if index != self.z_min.currentIndex():
            self.z_min.blockSignals(True)
            self.z_min.setCurrentIndex(index)
            self.z_min.blockSignals(False)

        b = self.bench
        idle = b.connected and not b.moving and not self.cal.busy
        on = idle and b.joint_on(self.joint_index)
        known = on and b.position_known(self.joint_index)
        for widget in (self.home_button, self.turns_button, self.down_button,
                       self.far_button, self.top_button):
            widget.setEnabled(on)
        self.origin_button.setEnabled(known)
        self.second_button.setEnabled(known and cal.origin is not None)
        self.go_origin_button.setEnabled(known and cal.origin is not None)
        self.reset_button.setEnabled(not self.cal.busy)

        self._show_marks(j, cal)
        result = calibrate.compute(j, cal, b.arm_config.lens)
        lines = []
        if self.cal.busy:
            lines.append(f'<b>Working:</b> {self.cal.message}  (Esc stops)')
        elif self.cal.message:
            lines.append(self.cal.message)
        if result.todo:
            lines.append('To do: ' + '; '.join(result.todo))
        lines += [f'<span style="color:#c60">{w}</span>' for w in result.warnings]
        self.status.setText('<br>'.join(lines))
        text = calibrate.snippet(j, result, when='') if result.values else ''
        if (self.joint_index, text) != self._shown:
            self._shown = (self.joint_index, text)
            self.snippet.setPlainText(
                calibrate.snippet(j, result) if result.values else '')
            why = calibrate.check(b.arm_config.path, j.name, result.values) \
                if result.values and b.arm_config.path else None
            self.check.setText('' if not result.values else
                               '<span style="color:green">arm_config accepts these values'
                               '</span>' if why is None else
                               f'<span style="color:#c00">arm_config: {why}</span>')
        self.copy_button.setEnabled(bool(result.values))

    def _show_marks(self, j, cal):
        def at(steps):
            if steps is None:
                return '-'
            origin = cal.origin if cal.origin is not None else 0
            return (f'{steps_to_display(j, steps - origin):.2f} {unit(j)}'
                    + ('' if cal.origin is not None else ' (from 0)'))
        parts = [f'origin {"set" if cal.origin is not None else "-"}']
        k = calibrate.kind(j)
        if k == 'marks' and j.homing.method != 'gate':
            parts.append(f'stop {at(cal.stop)}')
        elif k in ('turn', 'marks'):
            parts.append(f'gate {at(cal.gate)}')
        if k in ('jog', 'stall', 'focus'):
            parts.append(f'{"top" if k == "jog" else "stop"} {at(cal.stop)}')
            parts.append(f'{"bottom" if k == "jog" else "far"} {at(cal.far)}')
        if k == 'marks':
            parts.append(f'second {at(cal.second)}')
        if cal.turns:
            parts.append('turns ' + ', '.join(str(t) for t in cal.turns) + ' steps')
        self.marks.setText(' · '.join(parts))

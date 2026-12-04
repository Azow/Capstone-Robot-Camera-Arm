"""Start-up window: what preview.launch.py should run.

preview.launch.py runs this before starting any node (unless arm:=... was given on the command
line). It asks which arm to use (Simulator only, Simulated arm, Real arm + port), which editor tab
to open first, and a few advanced settings, and prints the choices as one JSON line on stdout.
Exit code 1 means Cancel: the launch then stops.

The last choices are remembered in ~/.config/camera_path/startup.json.

    python3 -m camera_path_editor.startup_dialog
"""

import glob
import json
import os
import sys

ARMS = (
    ('none', 'Simulator only',
     'RViz and the editor only; nothing is sent to any board.'),
    ('fake', 'Simulated arm',
     'A Python stand-in for the board, through the real bridge.\n'
     'The safe way to try Run on arm and the controller.'),
    ('serial', 'Real arm',
     'The Octopus board on a serial port.'),
)
TABS = (('planner', 'Planner'), ('controller', 'Controller'))

DEFAULTS = {
    'arm': 'none',
    'port': '/dev/octopus',
    'tab': 'planner',
    'sample_period': 0.02,
    'arrow_every': 5,
    'free_spin': False,
}


def settings_path():
    base = os.environ.get('XDG_CONFIG_HOME') or os.path.expanduser('~/.config')
    return os.path.join(base, 'camera_path', 'startup.json')


def clean(settings):
    """Settings with anything missing or invalid replaced by its default."""
    out = dict(DEFAULTS)
    if not isinstance(settings, dict):
        return out
    if settings.get('arm') in {a for a, _, _ in ARMS}:
        out['arm'] = settings['arm']
    if settings.get('tab') in {t for t, _ in TABS}:
        out['tab'] = settings['tab']
    if isinstance(settings.get('port'), str) and settings['port'].strip():
        out['port'] = settings['port'].strip()
    try:
        period = float(settings.get('sample_period', out['sample_period']))
        if 0.001 <= period <= 1.0:
            out['sample_period'] = period
    except (TypeError, ValueError):
        pass
    try:
        every = int(settings.get('arrow_every', out['arrow_every']))
        if every >= 1:
            out['arrow_every'] = every
    except (TypeError, ValueError):
        pass
    if isinstance(settings.get('free_spin'), bool):
        out['free_spin'] = settings['free_spin']
    return out


def load(path=None):
    try:
        with open(path or settings_path()) as f:
            return clean(json.load(f))
    except (OSError, ValueError):
        return dict(DEFAULTS)


def save(settings, path=None):
    path = path or settings_path()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            json.dump(clean(settings), f, indent=2)
    except OSError:
        pass        # not remembering is fine


def serial_ports():
    """Likely board ports, most specific first."""
    ports = ['/dev/octopus']
    for pattern in ('/dev/serial/by-id/*', '/dev/ttyACM*', '/dev/ttyUSB*'):
        ports += sorted(p for p in glob.glob(pattern) if p not in ports)
    return ports


def run_dialog(settings):
    """Show the window. Returns the chosen settings, or None for Cancel."""
    from python_qt_binding.QtCore import Qt
    from python_qt_binding.QtWidgets import (
        QApplication, QButtonGroup, QCheckBox, QComboBox, QDialog, QDialogButtonBox,
        QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QRadioButton, QSpinBox,
        QToolButton, QVBoxLayout, QWidget,
    )

    app = QApplication.instance() or QApplication(sys.argv[:1])  # noqa: F841 (must exist)
    dialog = QDialog()
    dialog.setWindowTitle('Camera Path: start')
    layout = QVBoxLayout(dialog)

    arm_box = QGroupBox('Arm')
    arm_layout = QVBoxLayout(arm_box)
    arm_group = QButtonGroup(dialog)
    arm_buttons = {}
    for key, label, tip in ARMS:
        button = QRadioButton(label)
        button.setToolTip(tip)
        arm_group.addButton(button)
        arm_buttons[key] = button
        arm_layout.addWidget(button)
        if key == 'serial':
            port_row = QHBoxLayout()
            port_row.setContentsMargins(24, 0, 0, 0)
            port_row.addWidget(QLabel('Port'))
            port_box = QComboBox()
            port_box.setEditable(True)
            ports = serial_ports()
            if settings['port'] not in ports:
                ports.insert(0, settings['port'])
            port_box.addItems(ports)
            port_box.setCurrentText(settings['port'])
            port_box.setMinimumWidth(260)
            port_row.addWidget(port_box, 1)
            arm_layout.addLayout(port_row)
    arm_buttons[settings['arm']].setChecked(True)
    hint = QLabel()
    hint.setWordWrap(True)
    hint.setStyleSheet('color: gray')
    arm_layout.addWidget(hint)

    def on_arm():
        key = next(k for k, b in arm_buttons.items() if b.isChecked())
        port_box.setEnabled(key == 'serial')
        hint.setText(next(tip for k, _, tip in ARMS if k == key).replace('\n', ' '))

    arm_group.buttonClicked.connect(lambda _b: on_arm())
    on_arm()
    layout.addWidget(arm_box)

    tab_box = QGroupBox('Open in')
    tab_layout = QHBoxLayout(tab_box)
    tab_buttons = {}
    for key, label in TABS:
        button = QRadioButton(label)
        tab_buttons[key] = button
        tab_layout.addWidget(button)
    tab_layout.addStretch()
    tab_buttons[settings['tab']].setChecked(True)
    tab_note = QLabel('You can switch between them at any time in the editor.')
    tab_note.setStyleSheet('color: gray')
    layout.addWidget(tab_box)
    layout.addWidget(tab_note)

    advanced_toggle = QToolButton()
    advanced_toggle.setText('Advanced')
    advanced_toggle.setCheckable(True)
    advanced_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
    advanced_toggle.setArrowType(Qt.RightArrow)
    advanced_toggle.setStyleSheet('QToolButton { border: none; }')
    advanced = QWidget()
    form = QFormLayout(advanced)
    period_box = QDoubleSpinBox()
    period_box.setDecimals(3)
    period_box.setRange(0.001, 1.0)
    period_box.setSingleStep(0.005)
    period_box.setSuffix(' s')
    period_box.setValue(settings['sample_period'])
    period_box.setToolTip('Seconds between dense path points (drawing and IK use the same)')
    every_box = QSpinBox()
    every_box.setRange(1, 1000)
    every_box.setValue(settings['arrow_every'])
    every_box.setToolTip('Draw an aim arrow on every Nth dense point')
    free_spin_box = QCheckBox('Ignore the Theta and Yaw limits (testing aid)')
    free_spin_box.setChecked(settings['free_spin'])
    form.addRow('Sample period', period_box)
    form.addRow('Aim arrow every', every_box)
    form.addRow('Free spin', free_spin_box)
    advanced.setVisible(False)

    def on_advanced(shown):
        advanced.setVisible(shown)
        advanced_toggle.setArrowType(Qt.DownArrow if shown else Qt.RightArrow)
        dialog.adjustSize()

    advanced_toggle.toggled.connect(on_advanced)
    layout.addWidget(advanced_toggle)
    layout.addWidget(advanced)

    buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
    buttons.button(QDialogButtonBox.Ok).setText('Start')
    buttons.button(QDialogButtonBox.Ok).setDefault(True)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    buttons.button(QDialogButtonBox.Ok).setFocus()

    if dialog.exec_() != QDialog.Accepted:
        return None
    return clean({
        'arm': next(k for k, b in arm_buttons.items() if b.isChecked()),
        'port': port_box.currentText(),
        'tab': next(k for k, b in tab_buttons.items() if b.isChecked()),
        'sample_period': period_box.value(),
        'arrow_every': every_box.value(),
        'free_spin': free_spin_box.isChecked(),
    })


def main():
    chosen = run_dialog(load())
    if chosen is None:
        sys.exit(1)
    save(chosen)
    print(json.dumps(chosen), flush=True)


if __name__ == '__main__':
    main()

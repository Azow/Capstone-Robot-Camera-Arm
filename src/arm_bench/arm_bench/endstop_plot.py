"""The Home & offset tab's endstop graph: one lane per joint, its endstop pin level (0/1)
against time (endstop_trace.EndstopTrace has the data). Gate joints are shaded where the pin
reads blocked (arm.yaml's gate_blocked_reads); the picked joint's lane is highlighted."""

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

from arm_bridge import protocol as p

from arm_bench.endstop_trace import WINDOW_S

LINE = QColor('#2a7de1')
BLOCKED = QColor(230, 140, 30, 70)
PICKED = QColor(42, 125, 225, 28)


def _runs(samples, i, now):
    """Joint i's samples as [(start, end, level or None)], equal neighbours merged."""
    out = []
    for k, (t, levels) in enumerate(samples):
        t_next = samples[k + 1][0] if k + 1 < len(samples) else now
        v = None if levels is None else int(levels[i])
        if out and out[-1][2] == v:
            out[-1][1] = t_next
        else:
            out.append([t, t_next, v])
    return out


class EndstopPlot(QWidget):

    def __init__(self, joints):
        super().__init__()
        self.joints = joints        # arm_config joints, board order
        self.samples = []
        self.picked = None          # board index of the picked joint
        self.setFixedHeight(240)     # the boxes above get the rest of the page
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def set_data(self, samples, picked):
        self.samples = list(samples)
        self.picked = picked
        self.update()

    def _blocked_level(self, i):
        """The level that means blocked, for a gate joint; None for the others."""
        h = self.joints[i].homing
        return h.blocked_reads if h is not None and h.method == 'gate' else None

    def paintEvent(self, event):
        painter = QPainter(self)
        pal = self.palette()
        painter.fillRect(self.rect(), pal.base())
        text = pal.text().color()
        faint = QColor(text)
        faint.setAlpha(60)
        left, top, right, bottom = 250, 6, 10, 22
        area = QRectF(left, top, self.width() - left - right, self.height() - top - bottom)
        if area.width() < 40 or area.height() < 40:
            return
        n = len(p.JOINTS)
        lane_h = area.height() / n
        now = self.samples[-1][0] if self.samples else 0.0
        t0 = now - WINDOW_S

        def x_of(t):
            return area.left() + area.width() * (t - t0) / WINDOW_S

        # Time axis: a tick every 5 s, labelled in seconds ago.
        painter.setPen(faint)
        for ago in range(0, int(WINDOW_S) + 1, 5):
            x = x_of(now - ago)
            painter.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()))
            painter.setPen(text)
            if ago == 0:       # at the right edge: end the label there
                painter.drawText(QRectF(x - 60, area.bottom() + 3, 60, 16), Qt.AlignRight,
                                 'now')
            else:
                painter.drawText(QRectF(x - 30, area.bottom() + 3, 60, 16), Qt.AlignCenter,
                                 f'-{ago} s')
            painter.setPen(faint)

        latest = next((lv for _, lv in reversed(self.samples) if lv is not None), None)
        for i, name in enumerate(p.JOINTS):
            lane = QRectF(area.left(), area.top() + i * lane_h, area.width(), lane_h)
            high, low = lane.top() + lane_h * 0.2, lane.bottom() - lane_h * 0.2
            blocked = self._blocked_level(i)
            if i == self.picked:
                painter.fillRect(QRectF(0, lane.top(), self.width(), lane_h), PICKED)
            painter.setPen(faint)
            painter.drawLine(QPointF(area.left(), lane.bottom()),
                             QPointF(area.right(), lane.bottom()))

            # The label: name, method, the level now (and what it means for a gate).
            urdf = self.joints[i].urdf_name
            kind = 'gate' if blocked is not None else (
                self.joints[i].homing.method if self.joints[i].homing else 'none')
            now_txt = '-'
            if latest is not None:
                v = int(latest[i])
                now_txt = str(v)
                if blocked is not None:
                    now_txt += '  blocked' if v == blocked else '  open'
            font = painter.font()
            font.setBold(i == self.picked)
            painter.setFont(font)
            painter.setPen(text)
            painter.drawText(QRectF(4, lane.top(), 110, lane_h),
                             Qt.AlignLeft | Qt.AlignVCenter, f'{urdf} ({kind})')
            painter.drawText(QRectF(114, lane.top(), left - 134, lane_h),
                             Qt.AlignLeft | Qt.AlignVCenter, now_txt)

            # The trace: a step line; gaps where the level is unknown; blocked shaded.
            pen = QPen(LINE, 2.5 if i == self.picked else 1.5)
            prev = None                # (x, y) of the last known level
            for t, t_end, v in _runs(self.samples, i, now):
                if v is None:
                    prev = None
                    continue
                x1, x2 = max(x_of(t), area.left()), x_of(t_end)
                y = high if v else low
                if blocked is not None and v == blocked and x2 > x1:
                    painter.fillRect(QRectF(x1, lane.top() + 1, x2 - x1, lane_h - 2), BLOCKED)
                painter.setPen(pen)
                if prev is not None and prev[1] != y:
                    painter.drawLine(QPointF(x1, prev[1]), QPointF(x1, y))   # the edge
                painter.drawLine(QPointF(x1, y), QPointF(x2, y))
                prev = (x2, y)
            painter.setPen(faint)
            painter.drawText(QRectF(area.left() - 14, high - 8, 12, 16), Qt.AlignRight, '1')
            painter.drawText(QRectF(area.left() - 14, low - 8, 12, 16), Qt.AlignRight, '0')
        font = painter.font()
        font.setBold(False)
        painter.setFont(font)
        if not any(lv is not None for _, lv in self.samples):
            painter.setPen(text)
            painter.drawText(area, Qt.AlignCenter, 'No endstop readings yet')

"""The focus calibration graph: ring angle (deg) against distance (cm). Each measured distance is
a dot at its mean, with a bar from its lowest to its highest reading when there are repeats;
the line is the curve the lens table gives (focus_cal.FocusCalibration.curve, the same as
camera_path_ik's lens model). The picked distance is highlighted, and the ring's angle now is
a dashed line."""

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QColor, QPainter, QPainterPath, QPen
from python_qt_binding.QtWidgets import QSizePolicy, QWidget

LINE = QColor('#2a7de1')
DOT = QColor('#1b4f91')
PICKED = QColor('#e07b1a')
NOW = QColor('#2e9d4f')
GRID = QColor(128, 128, 128, 60)
TEXT = QColor(110, 110, 110)
MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 62, 12, 10, 40


def _nice_step(span, ticks=5):
    """A round tick step (1, 2 or 5 x 10^n) giving about `ticks` ticks over span."""
    raw = span / ticks if span > 0 else 1.0
    mag = 10 ** int(f'{raw:e}'.split('e')[1])
    for m in (1, 2, 5, 10):
        if raw <= m * mag:
            return m * mag
    return 10 * mag


class FocusPlot(QWidget):

    def __init__(self):
        super().__init__()
        self.cal = None             # focus_cal.FocusCalibration
        self.picked = None          # distance, cm
        self.now = None             # ring angle now, deg (None: not known)
        self.setMinimumSize(320, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_data(self, cal, picked, now):
        self.cal, self.picked, self.now = cal, picked, now
        self.update()

    def _ranges(self):
        distances = self.cal.distances if self.cal else []
        angles = [a for d in distances for a in self.cal.readings[d]]
        if self.now is not None:
            angles.append(self.now)
        x0 = 0.0
        x1 = max(distances + [10.0]) * 1.15
        y1 = max(angles + [10.0]) * 1.1
        return x0, x1, 0.0, y1

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        plot = QRectF(MARGIN_L, MARGIN_T, w - MARGIN_L - MARGIN_R, h - MARGIN_T - MARGIN_B)
        x0, x1, y0, y1 = self._ranges()

        def px(x, y):
            return QPointF(plot.left() + (x - x0) / (x1 - x0) * plot.width(),
                           plot.bottom() - (y - y0) / (y1 - y0) * plot.height())

        # Grid and axes.
        painter.setPen(QPen(TEXT))
        step = _nice_step(x1 - x0)
        x = 0.0
        while x <= x1 + 1e-9:
            p = px(x, y0)
            painter.setPen(QPen(GRID))
            painter.drawLine(QPointF(p.x(), plot.top()), QPointF(p.x(), plot.bottom()))
            painter.setPen(QPen(TEXT))
            painter.drawText(QRectF(p.x() - 30, plot.bottom() + 3, 60, 16),
                             Qt.AlignHCenter | Qt.AlignTop, f'{x:g}')
            x += step
        step = _nice_step(y1 - y0)
        y = 0.0
        while y <= y1 + 1e-9:
            p = px(x0, y)
            painter.setPen(QPen(GRID))
            painter.drawLine(QPointF(plot.left(), p.y()), QPointF(plot.right(), p.y()))
            painter.setPen(QPen(TEXT))
            painter.drawText(QRectF(24, p.y() - 7, MARGIN_L - 30, 14),
                             Qt.AlignRight | Qt.AlignVCenter, f'{y:g}')
            y += step
        painter.drawText(QRectF(plot.left(), h - 18, plot.width(), 18),
                         Qt.AlignHCenter | Qt.AlignBottom, 'distance (cm)')
        painter.save()
        painter.translate(12, plot.center().y())
        painter.rotate(-90)
        painter.drawText(QRectF(-90, -9, 180, 18), Qt.AlignCenter, 'ring angle (deg)')
        painter.restore()
        painter.setPen(QPen(QColor(128, 128, 128), 1))
        painter.drawRect(plot)

        if self.now is not None:
            p = px(x0, self.now)
            pen = QPen(NOW, 1, Qt.DashLine)
            painter.setPen(pen)
            painter.drawLine(QPointF(plot.left(), p.y()), QPointF(plot.right(), p.y()))

        cal = self.cal
        if cal is None:
            return
        pts = cal.points()
        if pts:
            # The lens table's curve, from the nearest point out to the right edge (it heads
            # for 0 at infinity).
            path = QPainterPath()
            start = pts[0][0]
            n = 120
            for k in range(n + 1):
                d = start + (x1 - start) * k / n
                p = px(d, cal.curve(d))
                if k == 0:
                    path.moveTo(p)
                else:
                    path.lineTo(p)
            painter.setPen(QPen(LINE, 2))
            painter.setBrush(Qt.NoBrush)
            painter.drawPath(path)

        for d in cal.distances:
            values = cal.readings[d]
            picked = self.picked is not None and abs(d - self.picked) < 1e-9
            color = PICKED if picked else DOT
            if not values:
                if picked:   # where the target goes, no reading yet
                    painter.setPen(QPen(PICKED, 1, Qt.DotLine))
                    top, bottom = px(d, y1), px(d, y0)
                    painter.drawLine(top, bottom)
                continue
            painter.setPen(QPen(color, 2))
            if len(values) > 1:
                lo, hi = px(d, min(values)), px(d, max(values))
                painter.drawLine(lo, hi)
                painter.drawLine(QPointF(lo.x() - 4, lo.y()), QPointF(lo.x() + 4, lo.y()))
                painter.drawLine(QPointF(hi.x() - 4, hi.y()), QPointF(hi.x() + 4, hi.y()))
            painter.setBrush(color)
            painter.drawEllipse(px(d, cal.mean(d)), 4.5 if picked else 3.5,
                                4.5 if picked else 3.5)
        painter.end()

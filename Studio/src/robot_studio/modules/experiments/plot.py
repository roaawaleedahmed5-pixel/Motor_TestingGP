"""Interactive Qt charts. The recording path never calls plotting code."""
from PySide6.QtCharts import QChart, QChartView, QLineSeries, QScatterSeries, QValueAxis
from PySide6.QtCore import Qt, QPointF, Signal
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QToolTip


class Plot(QChartView):
    navigated = Signal()

    def __init__(self):
        super().__init__(QChart())
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setRubberBand(QChartView.RubberBand.RectangleRubberBand)
        self._drag = None
        self._revision = None
        self._axes = QValueAxis(), QValueAxis()
        self.chart().addAxis(self._axes[0], Qt.AlignmentFlag.AlignBottom)
        self.chart().addAxis(self._axes[1], Qt.AlignmentFlag.AlignLeft)
        self.chart().layout().setContentsMargins(0, 0, 0, 0)

    def draw(self, series, x_title, y_title, revision, auto_range=True, window=0):
        preserve = self._revision == revision and not auto_range
        self._revision = revision
        self.chart().removeAllSeries()
        left = low = float("inf")
        right = high = float("-inf")
        for index, (label, points, continuous) in enumerate(series):
            if not points:
                continue
            color = QColor(("#2673cb", "#c56a22", "#168773", "#9d4aa0")[index % 4])
            if continuous:
                line = QLineSeries()
                line.setPen(QPen(color, 1.5, Qt.PenStyle.DashLine))
            else:
                line = QScatterSeries()
                line.setColor(color)
                line.setBorderColor(color)
                line.setMarkerSize(5.0)
            line.setName(label)
            self.chart().addSeries(line)
            for axis in self._axes:
                line.attachAxis(axis)
            line.replace([QPointF(x, y) for x, y in points])
            left = min(left, min(x for x, _ in points))
            right = max(right, max(x for x, _ in points))
            low = min(low, min(y for _, y in points))
            high = max(high, max(y for _, y in points))
        self._axes[0].setTitleText(x_title)
        self._axes[1].setTitleText(y_title)
        self.chart().legend().setVisible(bool(self.chart().series()))
        if preserve:
            return
        if right == float("-inf"):
            self._axes[0].setRange(0, 1)
            self._axes[1].setRange(0, 1)
            return
        x_pad = max((right - left) * 0.02, 0.01)
        y_pad = max((high - low) * 0.05, 0.01)
        if window:
            left = max(left, right - window)
        self._axes[0].setRange(left - x_pad, right + x_pad)
        self._axes[1].setRange(low - y_pad, high + y_pad)

    def wheelEvent(self, event):
        self.navigated.emit()
        self.chart().zoom(1.25 if event.angleDelta().y() > 0 else 0.8)
        event.accept()

    def mousePressEvent(self, event):
        if event.button() in (Qt.MouseButton.LeftButton, Qt.MouseButton.MiddleButton):
            self.navigated.emit()
        if event.button() == Qt.MouseButton.MiddleButton:
            self._drag = event.position()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._drag is not None:
            delta = event.position() - self._drag
            self.chart().scroll(-delta.x(), delta.y())
            self._drag = event.position()
            return
        if self.chart().plotArea().contains(event.position()):
            point = self.chart().mapToValue(event.position())
            QToolTip.showText(event.globalPosition().toPoint(), f"{point.x():.4g}, {point.y():.6g}", self)
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MouseButton.MiddleButton:
            self._drag = None
            return
        super().mouseReleaseEvent(event)

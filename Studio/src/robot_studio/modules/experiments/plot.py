"""Interactive Qt charts. Capture and storage never call plotting code."""
from PySide6.QtCharts import QChart, QChartView, QLineSeries, QScatterSeries, QValueAxis
from PySide6.QtCore import QMargins, Qt, QPointF, Signal
from PySide6.QtGui import QColor, QCursor, QFont, QPainter, QPen
from PySide6.QtWidgets import QApplication, QGraphicsSimpleTextItem, QToolTip

MEASURED = ("#2673cb", "#168773", "#8751a2", "#665743")
REFERENCE = ("#bf691e", "#377cb0", "#b54871", "#6b8534")


def trace_segments(points, max_gap, *, staircase=False):
    """Break a line on sequence discontinuities and excessive time gaps."""
    segments = []
    last = None
    for x, y, seq in points:
        if last is None or seq != last[2] + 1 or not 0 < x-last[0] <= max_gap:
            segments.append([])
        elif staircase:
            segments[-1].append((x, last[1]))
        segments[-1].append((x, y))
        last = (x, y, seq)
    return segments


class Plot(QChartView):
    navigated = Signal()
    range_changed = Signal(float, float)

    def __init__(self, *, show_legend=True):
        super().__init__(QChart())
        self._show_legend = show_legend
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setRubberBand(QChartView.RubberBand.HorizontalRubberBand)
        self.setMouseTracking(True)
        self._drag = None
        self._data_range = None
        self._revision = None
        self._markers = ()
        self._event_labels = []
        self._axes = QValueAxis(), QValueAxis()
        self.chart().addAxis(self._axes[0], Qt.AlignmentFlag.AlignBottom)
        self.chart().addAxis(self._axes[1], Qt.AlignmentFlag.AlignLeft)
        self.chart().setMargins(QMargins(6, 5, 8, 4))
        self.chart().layout().setContentsMargins(0, 0, 0, 0)
        font = QFont(QApplication.font())
        font.setPointSizeF(max(8, font.pointSizeF() - 1))
        self.chart().setTitleFont(font)
        self.chart().legend().setFont(font)
        for axis in self._axes:
            axis.setLabelsFont(font)
            axis.setTitleFont(font)
        self.chart().legend().setAlignment(Qt.AlignmentFlag.AlignTop)
        self.setMinimumHeight(80)

    def time_range(self):
        axis = self._axes[0]
        return axis.min(), axis.max()

    def set_time_range(self, low, high):
        self._axes[0].setRange(low, high)
        self._place_event_labels()

    def draw(self, series, x_title, y_title, revision, auto_range=True, window=0,
             *, integer_axis=False, markers=(), empty="No observations for this signal"):
        preserve = self._revision == revision and not auto_range
        self._revision = revision
        self._markers = tuple(markers)
        for _, item in self._event_labels:
            item.setParentItem(None)
            self.chart().scene().removeItem(item)
        self._event_labels.clear()
        self.chart().removeAllSeries()
        left = low = float("inf")
        right = high = float("-inf")
        for index, (label, points, style, *color_arg) in enumerate(series):
            if not points:
                continue
            color = QColor(color_arg[0] if color_arg else (MEASURED + REFERENCE)[index % 8])
            if style in (True, "line", "solid"):
                line = QLineSeries()
                line.setPen(QPen(color, 1.5, Qt.PenStyle.SolidLine if style == "solid" else Qt.PenStyle.DashLine))
            else:
                line = QScatterSeries()
                line.setColor(color)
                line.setBorderColor(color)
                line.setMarkerSize(5.0)
                if style == "target":
                    line.setMarkerShape(QScatterSeries.MarkerShape.MarkerShapeRectangle)
            line.setName(label)
            self._add(line, points)
            left = min(left, min(x for x, _ in points))
            right = max(right, max(x for x, _ in points))
            low = min(low, min(y for _, y in points))
            high = max(high, max(y for _, y in points))
        has_data = right != float("-inf")
        self._data_range = (left, right) if has_data else None
        self.chart().setTitle("" if has_data else empty)
        self._axes[0].setTitleText(x_title)
        self._axes[1].setTitleText(y_title)
        self._axes[1].setTickCount(4)
        self._axes[0].setLabelFormat("%.0f" if integer_axis else "%.2g")
        self._axes[0].setTickCount(min(16, max(2, int(right-left)+1)) if integer_axis and has_data else 6)
        self.chart().legend().setVisible(has_data and self._show_legend)
        names = set()
        for graphic in self.chart().legend().markers():
            name = graphic.series().name()
            graphic.setVisible(name not in names)
            names.add(name)
        if not preserve:
            if has_data:
                x_pad = 0 if integer_axis and right > left else max((right - left) * 0.02, 0.01)
                y_pad = max((high - low) * 0.10, 0.01)
                self._axes[0].setRange(max(left, right-window) - x_pad if window else left - x_pad,
                                       right + x_pad)
                self._axes[1].setRange(low - y_pad, high + y_pad)
            else:
                self._axes[0].setRange(0, 1)
                self._axes[1].setRange(0, 1)
        if self._markers and has_data:
            events = QScatterSeries()
            events.setName("Events")
            events.setColor(QColor("#7951a5"))
            events.setBorderColor(QColor("#7951a5"))
            events.setMarkerShape(QScatterSeries.MarkerShape.MarkerShapeRectangle)
            events.setMarkerSize(7.0)
            y_axis = self._axes[1]
            self._add(events, [(x, y_axis.max() - 0.07*(y_axis.max()-y_axis.min()))
                               for x, _ in self._markers])
            events.hovered.connect(self._event_hovered)
            for x, text in self._markers:
                item = QGraphicsSimpleTextItem(text, self.chart())
                item.setFont(self._axes[0].labelsFont())
                item.setBrush(QColor("#65458b"))
                self._event_labels.append((x, item))
            self._place_event_labels()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._place_event_labels()

    def _place_event_labels(self):
        if not self._event_labels:
            return
        area = self.chart().plotArea()
        low, high = self.time_range()
        right_edge = area.left()
        for x, item in sorted(self._event_labels, key=lambda entry: entry[0]):
            point = self.chart().mapToPosition(QPointF(x, self._axes[1].max()))
            left = max(area.left(), min(point.x()+5, area.right()-item.boundingRect().width()))
            visible = low <= x <= high and left >= right_edge and area.height() > 28
            item.setVisible(visible)
            if visible:
                item.setPos(left, area.top()+1)
                right_edge = left + item.boundingRect().width()+8

    def _add(self, series, points):
        self.chart().addSeries(series)
        for axis in self._axes:
            series.attachAxis(axis)
        series.replace([QPointF(x, y) for x, y in points])

    def _event_hovered(self, point, entered):
        if entered:
            labels = [label for x, label in self._markers if abs(x - point.x()) < 1e-8]
            QToolTip.showText(QCursor.pos(), "\n".join(labels), self)

    def wheelEvent(self, event):
        self.navigated.emit()
        low, high = self.time_range()
        center = self.chart().mapToValue(event.position()).x()
        # A touchpad sends many small steps; one mouse notch is 120.
        factor = 0.8 ** (event.angleDelta().y() / 120)
        low, high = center + (low-center)*factor, center + (high-center)*factor
        if self._data_range is not None:        # never lose the data off-screen
            left, right = self._data_range
            margin = max(right-left, 0.01)
            low, high = max(low, left-margin), min(high, right+margin)
            if low >= high:
                low, high = left, right
        self.set_time_range(low, high)
        self.range_changed.emit(*self.time_range())
        event.accept()

    def mouseDoubleClickEvent(self, event):
        """Double-click shows all the data again."""
        if self._data_range is not None:
            left, right = self._data_range
            pad = max((right-left)*0.02, 0.01)
            self.set_time_range(left-pad, right+pad)
            self.range_changed.emit(*self.time_range())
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
            low, high = self.time_range()
            width = max(1, self.chart().plotArea().width())
            shift = (self._drag.x() - event.position().x()) * (high-low) / width
            self.set_time_range(low+shift, high+shift)
            self._drag = event.position()
            self.range_changed.emit(*self.time_range())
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
        if event.button() == Qt.MouseButton.LeftButton:
            self.range_changed.emit(*self.time_range())

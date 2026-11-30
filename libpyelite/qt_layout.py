"""Qt controls shared by the station simulator and its viewer."""

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QBoxLayout, QFrame, QHBoxLayout, QLayout, QScrollArea, QStyle, QVBoxLayout, QWidget


class ControlPage(QScrollArea):
    """Stack rows that cannot fit side by side, and scroll the page vertically."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.rows = []
        self._resize_timer = QTimer(self, singleShot=True, interval=0)
        self._resize_timer.timeout.connect(self._arrange_rows)
        content = QWidget()
        self.body = QVBoxLayout(content)
        self.body.setSizeConstraint(QLayout.SizeConstraint.SetMinAndMaxSize)
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setWidgetResizable(True)
        self.setWidget(content)

    def add_row(self, stretch=0):
        row = QHBoxLayout()
        self.body.addLayout(row, stretch)
        self.rows.append(row)
        return row

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._resize_timer.start()

    def _arrange_rows(self):
        margins = self.body.contentsMargins()
        # Reserve the scrollbar width so its appearance cannot flip the layout back and forth.
        available = (self.contentsRect().width() - margins.left() - margins.right()
                     - self.style().pixelMetric(QStyle.PixelMetric.PM_ScrollBarExtent))
        for row in self.rows:
            required = sum(row.itemAt(i).minimumSize().width() for i in range(row.count()))
            required += row.spacing() * (row.count() - 1)
            row.setDirection(QBoxLayout.Direction.LeftToRight if required <= available
                             else QBoxLayout.Direction.TopToBottom)

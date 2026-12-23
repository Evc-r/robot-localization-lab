"""Native plotting, controls and asynchronous comparison tools."""

import copy
import csv
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from engine import Session
from PySide6 import QtCore as C
from PySide6 import QtWidgets as W

cfg = json.loads(Path(__file__).with_name("settings.json").read_text(encoding="utf8"))
blue, orange, green, ink, gray, purple = (
    "#2369cc",
    "#d67a27",
    "#068774",
    "#213247",
    "#96a8be",
    "#8859bb",
)
colors = [orange, purple, blue, green, ink]
circle = np.array(
    [np.cos(np.linspace(0, 2 * np.pi, 101)), np.sin(np.linspace(0, 2 * np.pi, 101))]
).T


def fmt(x):
    return (
        "—"
        if x is None
        else f"{x:.5g}"
        if isinstance(x, (float, np.floating))
        else str(x)
    )


def matrix(data):
    def show(v):
        if isinstance(v, dict):
            return "\n" + matrix(v)
        if isinstance(v, (list, np.ndarray, tuple)):
            try:
                return np.array2string(
                    np.asarray(v), precision=5, threshold=45, suppress_small=True
                )
            except ValueError:
                return str(v)[:500]
        return fmt(v)

    return "\n\n".join(f"{k}   {show(v)}" for k, v in data.items())


class Canvas(pg.PlotWidget):
    def mousePressEvent(self, e):
        self.dragging = e.button() == C.Qt.LeftButton
        if self.dragging:
            self.send(e, True)
        else:
            super().mousePressEvent(e)

    def send(self, e, start):
        p = self.getViewBox().mapSceneToView(self.mapToScene(e.position().toPoint()))
        self.input(np.array([p.x(), p.y()]), start)

    def mouseMoveEvent(self, e):
        if getattr(self, "dragging", False):
            self.send(e, False)
        else:
            super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if getattr(self, "dragging", False):
            self.dragging = False
        else:
            super().mouseReleaseEvent(e)


class Lab(W.QWidget):
    def __init__(self, title, legend, extent):
        super().__init__()
        self.setWindowTitle(title)
        self.resize(1290, 820)
        self.session = Session()
        self.o = copy.deepcopy(cfg["o"])
        self.controls = {}
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.pool = ThreadPoolExecutor(1)
        layout = W.QVBoxLayout(self)
        bar = W.QHBoxLayout()
        layout.addLayout(bar)
        heading = W.QLabel(title)
        heading.setStyleSheet("font-size:21px;font-weight:600;padding:8px")
        bar.addWidget(heading)
        bar.addStretch()
        self.play = self.button("Run", self.toggle, bar)
        self.play.setStyleSheet("background:#2369cc;color:white")
        self.button("Step", lambda: (self.stop(), self.tick()), bar)
        self.button("Reset", self.reset, bar)
        self.compare = self.button("Compare", self.benchmark, bar)
        self.button("Export CSV", self.export, bar)
        body = W.QSplitter()
        layout.addWidget(body, 1)
        scroll = W.QScrollArea()
        scroll.setWidgetResizable(True)
        panel = W.QWidget()
        scroll.setWidget(panel)
        self.form = W.QFormLayout(panel)
        self.form.setRowWrapPolicy(W.QFormLayout.WrapLongRows)
        body.addWidget(scroll)
        middle = W.QWidget()
        col = W.QVBoxLayout(middle)
        body.addWidget(middle)
        caption = W.QLabel(legend)
        caption.setWordWrap(True)
        col.addWidget(caption)
        self.canvas = Canvas()
        self.canvas.input = self.pointer
        self.canvas.setMinimumSize(220, 180)
        self.canvas.setAspectLocked()
        self.canvas.setRange(
            xRange=(-extent, extent), yRange=(-extent * 0.8, extent * 0.8)
        )
        self.canvas.setLabel("bottom", "X", "m")
        self.canvas.setLabel("left", "Y", "m")
        self.canvas.showGrid(x=True, y=True, alpha=0.2)
        col.addWidget(self.canvas, 4)
        self.status = W.QLabel()
        self.status.setWordWrap(True)
        col.addWidget(self.status)
        self.graph = pg.PlotWidget()
        self.graph.showGrid(x=True, y=True, alpha=0.25)
        col.addWidget(self.graph, 1)
        self.tabs = W.QTabWidget()
        body.addWidget(self.tabs)
        self.math = W.QPlainTextEdit()
        self.math.setReadOnly(True)
        self.math.setLineWrapMode(W.QPlainTextEdit.WidgetWidth)
        self.math.setStyleSheet("font:12px Consolas;padding:6px")
        self.tabs.addTab(self.math, "Matrices")
        self.table = W.QTableWidget()
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.tabs.addTab(self.table, "Results")
        self.tabs.currentChanged.connect(
            lambda: self.render() if hasattr(self, "r") else None
        )
        body.setSizes([285, 660, 330])
        self.graph.scene().sigMouseMoved.connect(self.hover)
        self.series = []
        self.rows = []
        self.items = {}

    def button(self, label, fn, bar=None):
        b = W.QPushButton(label)
        b.clicked.connect(lambda: fn())
        if bar is None:
            self.form.addRow(b)
        else:
            bar.addWidget(b)
        return b

    def section(self, name):
        l = W.QLabel(name)
        l.setStyleSheet("color:#2369cc;font-weight:600;padding-top:10px")
        self.form.addRow(l)

    def field(self, key, label, lo=0, hi=10, step=0.1, choices=None, change=None):
        value = self.o[key]
        if choices:
            w = W.QComboBox()
            w.addItems(choices)
            w.setCurrentIndex(value if isinstance(value, int) else choices.index(value))
            signal = (
                w.currentIndexChanged
                if isinstance(value, int)
                else w.currentTextChanged
            )
        elif isinstance(value, bool):
            w = W.QCheckBox()
            w.setChecked(value)
            signal = w.toggled
        else:
            w = W.QDoubleSpinBox() if step != int(step) else W.QSpinBox()
            if isinstance(w, W.QDoubleSpinBox):
                w.setDecimals(max(2, int(-np.log10(step)) + 1))
            w.setRange(lo, hi)
            w.setSingleStep(step)
            w.setValue(value)
            w.setKeyboardTracking(False)
            signal = w.valueChanged

        def update(v):
            self.o[key] = v
            (change or self.refresh)()

        signal.connect(update)
        self.form.addRow(label, w)
        self.controls[key] = w
        return w

    def setval(self, key, v):
        w = self.controls[key]
        with C.QSignalBlocker(w):
            if isinstance(w, W.QCheckBox):
                w.setChecked(v)
            elif isinstance(w, W.QComboBox):
                if isinstance(v, str):
                    w.setCurrentText(v)
                else:
                    w.setCurrentIndex(v)
            else:
                w.setValue(v)
        self.o[key] = v

    def draw(self, key, points, color, width=1.6, size=0, symbol="o"):
        if key not in self.items:
            self.items[key] = self.canvas.plot(
                pen=pg.mkPen(color, width=width) if width else None,
                symbol=symbol if size else None,
                symbolSize=size,
                symbolBrush=color,
                symbolPen=None,
                connect="finite",
            )
        p = np.asarray(points).reshape(-1, 2)
        self.items[key].setData(p[:, 0], p[:, 1])

    def begin(self):
        for item in self.items.values():
            item.clear()

    def inspect(self, d):
        if self.tabs.currentWidget() == self.math:
            b = self.math.verticalScrollBar()
            y = b.value()
            self.math.setPlainText(matrix(d))
            b.setValue(y)

    def hover(self, pos):
        x = round(self.graph.getViewBox().mapSceneToView(pos).x())
        values = [fmt(v[x]) for v, c in self.series if 0 <= x < len(v)]
        self.graph.setToolTip(f"Sample {x}   " + "  /  ".join(values) if values else "")

    def chart(self, title, lines):
        self.series = lines
        self.graph.clear()
        self.graph.setTitle(title, color=ink, size="10pt")
        for values, color in lines:
            self.graph.plot(np.asarray(values, float), pen=pg.mkPen(color, width=2))

    def toggle(self):
        if self.timer.isActive():
            self.stop()
        else:
            self.timer.start(self.interval)
            self.play.setText("Pause")

    def stop(self):
        self.timer.stop()
        self.play.setText("Run")

    def results(self, headers, rows):
        self.rows = [headers, *rows]
        self.table.setColumnCount(len(headers))
        self.table.setHorizontalHeaderLabels(headers)
        self.table.setRowCount(len(rows))
        for i, row in enumerate(rows):
            for j, v in enumerate(row):
                self.table.setItem(i, j, W.QTableWidgetItem(fmt(v)))
        self.table.resizeColumnsToContents()

    def export(self):
        if not self.rows:
            return W.QMessageBox.information(self, "Results", "Run Compare first.")
        path = W.QFileDialog.getSaveFileName(
            self, "Results", "results.csv", "CSV (*.csv)"
        )[0]
        if path:
            with open(path, "w", newline="", encoding="utf8") as f:
                csv.writer(f).writerows(self.rows)

    def benchmark(self):
        self.stop()
        self.compare.setEnabled(False)
        self.compare.setText("Running…")
        task = self.experiment()
        future = self.pool.submit(task)

        def poll():
            if not future.done():
                return C.QTimer.singleShot(80, self, poll)
            self.compare.setEnabled(True)
            self.compare.setText("Compare")
            try:
                headers, rows, lines = future.result()
                self.tabs.setCurrentWidget(self.table)
                self.results(headers, rows)
                if hasattr(self, "comparison_history"):
                    self.export_history = self.comparison_history
                self.chart("Comparison · error (m) by sample", lines)
            except Exception as e:
                W.QMessageBox.warning(self, "Comparison", str(e))

        poll()


def application():
    app = W.QApplication([])
    app.setStyle("Fusion")
    app.setStyleSheet(
        'QWidget{background:#f6f8fb;color:#213247;font:13px "Segoe UI"} QPushButton,QAbstractSpinBox,QComboBox,QPlainTextEdit,QTableWidget{background:white;border:1px solid #d6dfe9;border-radius:4px;padding:5px} QPushButton:hover{background:#e0ecfb} QTabBar::tab{padding:9px} QTabBar::tab:selected{color:#2369cc;background:white}'
    )
    pg.setConfigOptions(background="w", foreground=ink, antialias=True)
    return app


def launch(cls):
    app = application()
    win = cls()
    win.show()
    app.exec()

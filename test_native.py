import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import numpy as np
from main import Robot
from PySide6.QtWidgets import QApplication


def test_desktop():
    app = QApplication.instance() or QApplication([])
    w = Robot()
    w.show()
    app.processEvents()
    w.toggle()
    assert w.timer.isActive()
    w.stop()
    w.pointer(np.array([0.4, 0.6]), True)
    w.pointer(np.array([0.45, 0.7]), False)
    w.tick()
    w.tabs.setCurrentIndex(1)
    w.tabs.setCurrentIndex(0)
    assert w.math.toPlainText()
    w.reset()
    for key, control in w.controls.items():
        if hasattr(control, "setCurrentIndex"):
            for i in range(control.count()):
                control.setCurrentIndex(i)
        elif hasattr(control, "setChecked"):
            control.toggle()
            control.toggle()
    w.tick()
    app.processEvents()
    w.close()

"""Render the Simple Test page with a simulated recording. No hardware commands.

    uv run python tests/render_simple_studio.py docs/images/simple
"""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication

from robot_studio.communication.protocol import ModeState
from robot_studio.main_window import MainWindow
import test_simple_studio as simulated


def main():
    destination = Path(sys.argv[1])
    destination.mkdir(parents=True, exist_ok=True)
    app = QApplication([])
    font = Path("C:/Windows/Fonts/segoeui.ttf")
    if font.is_file():     # the offscreen Qt platform has no system fonts
        family = QFontDatabase.applicationFontFamilies(QFontDatabase.addApplicationFont(str(font)))[0]
        QFontDatabase.addApplicationFont(str(font.with_name("segoeuib.ttf")))
        app.setFont(QFont(family, 9))
    with TemporaryDirectory() as scratch:
        window = MainWindow()
        window.experiments.root = Path(scratch)
        window.resize(1180, 760)
        window.show()
        simple = window.simple_view

        def capture(name):
            app.processEvents()
            simple.refresh()
            app.processEvents()
            window.grab().save(str(destination / f"{name}.png"))

        window.ports.clear()
        window.ports.addItem("COM3")
        window._controls()
        capture("1-start")
        window._connected = True
        window._mode_node = 4
        window._capabilities = frozenset({"MODE_OBSERVE1", "MODE_OBSERVE20", "MODE_OBSERVE_AUX1", "MODE3_PROFILE1",
                                          "MODE3_SPEED166"})
        window.status.setText("Detection complete")
        simple.supply.setCurrentIndex(simple.supply.findData(24))
        simple.test.setCurrentIndex(simple.test.findData(3))
        simple.name.setText("J4 velocity test")
        window._controls()
        capture("2-ready")
        simulated.DEMANDS = (30, 0, -30, 0, 30, 50, 30, 0)
        simulated.velocity_run(window.experiments, samples=160)
        window.mode_view._session.initialized(window.mode_view.settings())
        window._mode_status(ModeState(5, 3, 16, 16, 0, 0, 0x414, "NONE"))
        capture("3-done")
        simple.saved.setText("Saved for MATLAB: C:\\Users\\<you>\\AppData\\Local\\GP Robot Studio\\"
                             "experiments\\<run id>\\matlab_data.csv")
        capture("3-done")
        for name, page in (("4-results", window.experiments_view), ("6-standstill", window.acquisition_view),
                           ("7-settings", window.settings_page)):
            window.tabs.setCurrentWidget(page)
            capture(name)
        window.tabs.setCurrentWidget(simple)
        window.resize(1180, 980)
        simple.test.setCurrentIndex(simple.test.findData("custom"))
        simple.name.setText("J4 custom speeds")
        window._mode_status(ModeState(1, 3, 0, 16, 0, 0, 0x414, "NONE"))
        capture("5-custom")
        window._motion_state = 0
        window.close()
        app.processEvents()


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).parent))
    main()

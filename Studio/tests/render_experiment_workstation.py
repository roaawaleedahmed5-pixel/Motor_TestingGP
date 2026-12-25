"""Render the workstation with synthetic evidence and no hardware commands."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication

from robot_studio.main_window import MainWindow
from robot_studio.modules.experiments.datasets import demonstrations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--font", type=Path, help="Optional font file for a headless Qt platform")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=860)
    options = parser.parse_args()
    app = QApplication([])
    if options.font:
        font_id = QFontDatabase.addApplicationFont(str(options.font))
        if font_id < 0:
            raise ValueError(f"Unable to load {options.font}")
        app.setFont(QFont(QFontDatabase.applicationFontFamilies(font_id)[0], 10))
    options.destination.mkdir(parents=True, exist_ok=True)

    with TemporaryDirectory() as scratch:
        window = MainWindow()
        page = window.experiments_view
        page.session.root = Path(scratch)
        runs = demonstrations(page.session.root)
        window.tabs.setCurrentWidget(page)
        window.resize(options.width, options.height)
        window.show()
        app.processEvents()
        if window.width() > options.width or window.height() > options.height:
            raise RuntimeError(f"Window minimum exceeds screenshot viewport: {window.size()}")
        window.tabs.parentWidget().setSizes([max(300, options.height-150), 80])

        def capture(name):
            app.processEvents()
            if not window.grab().save(str(options.destination / f"{name}.png")):
                raise OSError(f"Could not save {name}")

        try:
            page.tabs.setCurrentWidget(page.setup_page)
            page.kind.setCurrentIndex(3)
            capture("experiment-setup")
            page._replay([runs[2]])
            capture("live-analysis-replay")
            page._show_results([runs[3]])
            page.category.setCurrentText("Shutdown verification")
            page.diagnostics.setCurrentIndex(1)
            page.tabs.setCurrentWidget(page.results_page)
            capture("results-diagnostics")
            page._load_history()
            page.history.selectRow(0)
            page.tabs.setCurrentWidget(page.history_page)
            capture("experiment-history")
        finally:
            window.close()


if __name__ == "__main__":
    main()

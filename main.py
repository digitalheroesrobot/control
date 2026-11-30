#!/usr/bin/env python3
"""OpenArmX Robot Control Station application entry point."""

import sys

from PySide6.QtWidgets import QApplication

from control_station.common import STYLE
from control_station.main_window import MainWindow


def main() -> int:
    """Create and run the Control Station application."""
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)

    window = MainWindow()
    window.show()

    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())

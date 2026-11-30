"""Application bootstrap."""

import sys

from PySide6.QtWidgets import QApplication

from .common import STYLE, cleanup_all_ros_rviz_processes
from .window import MainWindow


def main() -> int:
    """Create and run the Qt application."""
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)

    window = MainWindow()
    window.show()
    return app.exec()

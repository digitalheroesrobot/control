
#!/usr/bin/env python3
# ============================================================
# OPENARMX ROBOT CONTROL STATION
#
# VERSION: 1.0 FOUNDATION
# FRAMEWORK: PySide6
# PLATFORM: Ubuntu 22.04 / ROS2 Humble
#
# FOUR MAIN PAGES:
#   01 DEVICE CONNECTION
#   02 ROBOT CONTROL
#   03 ROBOT STATUS
#   04 PARAMETERS
#
# PURPOSE:
#   Establish the complete application framework.
#   Hardware and ROS functions will be added later.
# ============================================================

import sys
from datetime import datetime

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QFrame,
    QLabel,
    QPushButton,
    QTabWidget,
    QPlainTextEdit,
    QProgressBar,
)


# ============================================================
# GLOBAL COLOR SYSTEM
# ============================================================

COLORS = {
    "bg": "#070B10",
    "panel": "#0D141C",
    "panel2": "#111B25",
    "border": "#20303D",

    "cyan": "#00E5FF",
    "green": "#00FF9C",
    "orange": "#FF9F1C",
    "red": "#FF3B5C",
    "yellow": "#FFD166",

    "text": "#DCEAF2",
    "dim": "#718895",
}


# ============================================================
# GLOBAL STYLE
# ============================================================

STYLE = f"""
QMainWindow, QWidget {{
    background-color: {COLORS['bg']};
    color: {COLORS['text']};
    font-family: "DejaVu Sans";
    font-size: 10px;
}}

QFrame#Panel {{
    background-color: {COLORS['panel']};
    border: 1px solid {COLORS['border']};
    border-radius: 5px;
}}

QFrame#SubPanel {{
    background-color: {COLORS['panel2']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
}}

QLabel#Brand {{
    color: {COLORS['cyan']};
    font-size: 23px;
    font-weight: bold;
}}

QLabel#BrandSub {{
    color: {COLORS['text']};
    font-size: 11px;
    font-weight: bold;
}}

QLabel#Section {{
    color: {COLORS['cyan']};
    font-size: 11px;
    font-weight: bold;
}}

QLabel#Dim {{
    color: {COLORS['dim']};
}}

QLabel#Value {{
    color: {COLORS['green']};
    font-size: 17px;
    font-weight: bold;
}}

QPushButton {{
    background-color: {COLORS['panel2']};
    color: {COLORS['text']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
    padding: 9px;
    font-weight: bold;
}}

QPushButton:hover {{
    border: 1px solid {COLORS['cyan']};
    color: {COLORS['cyan']};
}}

QTabWidget::pane {{
    border: 1px solid {COLORS['border']};
    background-color: {COLORS['bg']};
}}

QTabBar::tab {{
    background-color: {COLORS['panel']};
    color: {COLORS['dim']};
    padding: 13px 22px;
    margin-right: 3px;
    border: 1px solid {COLORS['border']};
    border-bottom: none;
    font-weight: bold;
}}

QTabBar::tab:selected {{
    background-color: {COLORS['panel2']};
    color: {COLORS['cyan']};
    border-top: 2px solid {COLORS['cyan']};
}}

QPlainTextEdit {{
    background-color: #080E13;
    color: {COLORS['text']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
    padding: 7px;
    font-family: "DejaVu Sans Mono";
    font-size: 9px;
}}

QProgressBar {{
    background-color: #080E13;
    border: 1px solid {COLORS['border']};
    border-radius: 3px;
    text-align: center;
    color: {COLORS['text']};
    height: 12px;
}}

QProgressBar::chunk {{
    background-color: {COLORS['cyan']};
}}
"""


# ============================================================
# REUSABLE HUD PANEL
# ============================================================

class HUDPanel(QFrame):

    def __init__(self, title, parent=None):

        super().__init__(parent)

        self.setObjectName("Panel")

        self.layout = QVBoxLayout(self)

        self.layout.setContentsMargins(12, 12, 12, 12)
        self.layout.setSpacing(10)

        heading = QLabel(title)

        heading.setObjectName("Section")

        self.layout.addWidget(heading)

    def add_widget(self, widget):

        self.layout.addWidget(widget)

    def add_layout(self, layout):

        self.layout.addLayout(layout)


# ============================================================
# COMMON PLACEHOLDER
# ============================================================

class PlaceholderPage(QWidget):

    def __init__(self, title, description):

        super().__init__()

        layout = QVBoxLayout(self)

        layout.setContentsMargins(15, 15, 15, 15)
        layout.setSpacing(12)

        heading = QLabel(title)

        heading.setObjectName("Section")

        layout.addWidget(heading)

        desc = QLabel(description)

        desc.setObjectName("Dim")
        desc.setWordWrap(True)

        layout.addWidget(desc)

        layout.addStretch()


# ============================================================
# PAGE 01 - DEVICE CONNECTION
# ============================================================

class DevicePage(QWidget):

    def __init__(self):

        super().__init__()

        main = QVBoxLayout(self)

        main.setContentsMargins(12, 12, 12, 12)
        main.setSpacing(12)

        heading = QLabel("DEVICE CONNECTION")

        heading.setObjectName("Section")

        main.addWidget(heading)

        description = QLabel(
            "CAN COMMUNICATION / MOTOR INITIALIZATION"
        )

        description.setObjectName("Dim")

        main.addWidget(description)

        grid = QGridLayout()

        grid.addWidget(
            self.create_can_panel("CAN0", "RIGHT ARM"),
            0, 0
        )

        grid.addWidget(
            self.create_can_panel("CAN1", "LEFT ARM"),
            0, 1
        )

        main.addLayout(grid)

        motor = HUDPanel("MOTOR ZERO INITIALIZATION")

        motor.add_widget(
            QLabel("LEFT ARM MOTOR ZERO")
        )

        motor.add_widget(
            QLabel("RIGHT ARM MOTOR ZERO")
        )

        zero_button = QPushButton(
            "MOTOR ZERO INITIALIZATION"
        )

        zero_button.setMinimumHeight(42)

        zero_button.setStyleSheet(
            f"color: {COLORS['orange']};"
            f"border: 1px solid {COLORS['orange']};"
        )

        zero_button.clicked.connect(
            lambda: None
        )

        motor.add_widget(zero_button)

        warning = QLabel(
            "HARDWARE INITIALIZATION NOT CONNECTED"
        )

        warning.setStyleSheet(
            f"color: {COLORS['orange']};"
        )

        motor.add_widget(warning)

        main.addWidget(motor)

        main.addStretch()

    def create_can_panel(self, can, arm):

        panel = HUDPanel(f"{can}  /  {arm}")

        status = QLabel("NOT CONNECTED")

        status.setObjectName("Value")

        panel.add_widget(status)

        panel.add_widget(
            QLabel("CLASSIC CAN  |  1 Mbps")
        )

        button = QPushButton(
            f"CONNECT {can}"
        )

        button.setMinimumHeight(40)

        button.clicked.connect(
            lambda: None
        )

        panel.add_widget(button)

        panel.add_widget(
            QLabel("USB DEVICE: NOT CHECKED")
        )

        return panel


# ============================================================
# PAGE 02 - ROBOT CONTROL
# ============================================================

class RobotControlPage(PlaceholderPage):

    def __init__(self):

        super().__init__(
            "ROBOT CONTROL",
            "SIMULATION / REAL ROBOT / MOVEIT 2 / "
            "TRAJECTORY CONTROL"
        )

        grid = QGridLayout()

        modes = [
            ("SIMULATION", COLORS["cyan"]),
            ("REAL ROBOT", COLORS["orange"]),
        ]

        for i, (name, color) in enumerate(modes):

            panel = HUDPanel(name)

            button = QPushButton(
                f"START {name}"
            )

            button.setMinimumHeight(45)

            button.setStyleSheet(
                f"color: {color};"
                f"border: 1px solid {color};"
            )

            panel.add_widget(button)

            panel.add_widget(
                QLabel("LAUNCH NOT CONNECTED")
            )

            grid.addWidget(panel, 0, i)

        self.layout().addLayout(grid)


# ============================================================
# PAGE 03 - ROBOT STATUS
# ============================================================

class RobotStatusPage(PlaceholderPage):

    def __init__(self):

        super().__init__(
            "ROBOT STATUS MONITOR",
            "REAL-TIME TELEMETRY / JOINT / TCP / MOTOR"
        )

        grid = QGridLayout()

        for title in [
            "LEFT ARM",
            "RIGHT ARM",
            "LEFT TCP",
            "RIGHT TCP",
            "CAN COMMUNICATION",
            "MOTOR DIAGNOSTICS",
        ]:

            panel = HUDPanel(title)

            value = QLabel("--")

            value.setObjectName("Value")

            panel.add_widget(value)

            panel.add_widget(
                QLabel("WAITING FOR ROS DATA")
            )

            grid.addWidget(
                panel,
                grid.count() // 2,
                grid.count() % 2
            )

        self.layout().addLayout(grid)


# ============================================================
# PAGE 04 - PARAMETERS
# ============================================================

class ParametersPage(PlaceholderPage):

    def __init__(self):

        super().__init__(
            "PARAMETER SETTINGS",
            "ROBOT CONFIGURATION / MOTION / SERVO"
        )

        grid = QGridLayout()

        for title in [
            "CAN CONFIGURATION",
            "JOINT LIMITS",
            "MOTION PARAMETERS",
            "TCP CONFIGURATION",
            "SERVO PARAMETERS",
            "PLAYBACK PARAMETERS",
        ]:

            panel = HUDPanel(title)

            panel.add_widget(
                QLabel("CONFIGURATION NOT LOADED")
            )

            button = QPushButton("OPEN SETTINGS")

            panel.add_widget(button)

            grid.addWidget(
                panel,
                grid.count() // 2,
                grid.count() % 2
            )

        self.layout().addLayout(grid)


# ============================================================
# MAIN WINDOW
# ============================================================

class MainWindow(QMainWindow):

    def __init__(self):

        super().__init__()

        self.setWindowTitle(
            "OPENARMX ROBOT CONTROL STATION"
        )

        self.resize(1440, 900)

        self.init_ui()

        self.start_clock()

    # --------------------------------------------------------
    # UI
    # --------------------------------------------------------

    def init_ui(self):

        central = QWidget()

        self.setCentralWidget(central)

        main = QVBoxLayout(central)

        main.setContentsMargins(10, 10, 10, 8)
        main.setSpacing(8)

        main.addWidget(self.create_header())

        # MAIN TABS
        self.tabs = QTabWidget()

        self.tabs.setDocumentMode(True)

        self.tabs.addTab(
            DevicePage(),
            "01  DEVICE CONNECTION"
        )

        self.tabs.addTab(
            RobotControlPage(),
            "02  ROBOT CONTROL"
        )

        self.tabs.addTab(
            RobotStatusPage(),
            "03  ROBOT STATUS"
        )

        self.tabs.addTab(
            ParametersPage(),
            "04  PARAMETERS"
        )

        main.addWidget(self.tabs, 1)

        # COMMON EVENT CONSOLE
        main.addWidget(
            self.create_console()
        )

        # GLOBAL STATUS BAR
        main.addWidget(
            self.create_status_bar()
        )

    # --------------------------------------------------------
    # HEADER
    # --------------------------------------------------------

    def create_header(self):

        panel = QFrame()

        panel.setObjectName("Panel")

        layout = QHBoxLayout(panel)

        layout.setContentsMargins(15, 10, 15, 10)

        brand = QVBoxLayout()

        title = QLabel("OPENARMX")

        title.setObjectName("Brand")

        subtitle = QLabel(
            "ROBOT CONTROL STATION"
        )

        subtitle.setObjectName("BrandSub")

        brand.addWidget(title)
        brand.addWidget(subtitle)

        layout.addLayout(brand)

        layout.addStretch()

        system = QVBoxLayout()

        self.clock_label = QLabel("--:--:--")

        self.clock_label.setObjectName("Value")

        self.system_label = QLabel(
            "SYSTEM STANDBY"
        )

        self.system_label.setObjectName("Dim")

        system.addWidget(
            self.clock_label,
            alignment=Qt.AlignmentFlag.AlignRight
        )

        system.addWidget(
            self.system_label,
            alignment=Qt.AlignmentFlag.AlignRight
        )

        layout.addLayout(system)

        return panel

    # --------------------------------------------------------
    # COMMON CONSOLE
    # --------------------------------------------------------

    def create_console(self):

        panel = HUDPanel("SYSTEM EVENT MONITOR")

        self.console = QPlainTextEdit()

        self.console.setReadOnly(True)

        self.console.setMaximumHeight(105)

        panel.add_widget(self.console)

        self.write_log(
            "OPENARMX CONTROL STATION INITIALIZED"
        )

        self.write_log(
            "WAITING FOR HARDWARE CONNECTION"
        )

        return panel

    def write_log(self, message):

        timestamp = datetime.now().strftime(
            "%H:%M:%S"
        )

        self.console.appendPlainText(
            f"[{timestamp}] {message}"
        )

    # --------------------------------------------------------
    # GLOBAL STATUS
    # --------------------------------------------------------

    def create_status_bar(self):

        panel = QFrame()

        panel.setObjectName("Panel")

        layout = QHBoxLayout(panel)

        layout.setContentsMargins(10, 5, 10, 5)

        statuses = [
            "ROS2: STANDBY",
            "CAN0: OFFLINE",
            "CAN1: OFFLINE",
            "LEFT ARM: STANDBY",
            "RIGHT ARM: STANDBY",
        ]

        for item in statuses:

            label = QLabel(item)

            label.setObjectName("Dim")

            layout.addWidget(label)

            layout.addStretch()

        return panel

    # --------------------------------------------------------
    # CLOCK
    # --------------------------------------------------------

    def start_clock(self):

        timer = QTimer(self)

        timer.timeout.connect(
            self.update_clock
        )

        timer.start(1000)

        self.clock_timer = timer

        self.update_clock()

    def update_clock(self):

        self.clock_label.setText(
            datetime.now().strftime(
                "%Y-%m-%d  %H:%M:%S"
            )
        )


# ============================================================
# APPLICATION ENTRY
# ============================================================

def main():

    app = QApplication(sys.argv)

    app.setStyle("Fusion")

    app.setStyleSheet(STYLE)

    window = MainWindow()

    window.show()

    sys.exit(app.exec())


if __name__ == "__main__":

    main()

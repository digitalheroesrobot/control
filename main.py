#!/usr/bin/env python3
# ============================================================
# OPENARMX ROBOT CONTROL STATION
#
# VERSION: 1.1 - DEVICE CONNECTION / CAN SETUP
# FRAMEWORK: PySide6
# PLATFORM: Ubuntu 22.04 / ROS2 Humble
#
# PURPOSE:
#   Four-page control-station foundation.
#   DEVICE CONNECTION provides PEAK USB detection and
#   classic-CAN interface setup for can0/can1.
#
# SAFETY:
#   This page configures Linux CAN network interfaces only.
#   A blue indicator means the interface is configured and UP;
#   it does NOT prove motor communication or robot readiness.
# ============================================================

import json
import shutil
import subprocess
import sys
from datetime import datetime

from PySide6.QtCore import Qt, QTimer, QProcess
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
    QInputDialog,
    QLineEdit,
    QMessageBox,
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
    "blue": "#258BFF",
    "orange": "#FF9F1C",
    "red": "#FF3B5C",
    "yellow": "#FFD166",
    "dead": "#59616A",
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

QPushButton:disabled {{
    color: {COLORS['dim']};
    border-color: {COLORS['border']};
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
    PEAK_USB_ID = "0c72:0012"
    CAN_BITRATE = 1000000
    REFRESH_INTERVAL_MS = 3000

    def __init__(self, log_callback=None):
        super().__init__()

        self.log_callback = log_callback or (lambda message: None)
        self.can_process = None
        self.process_output = ""

        self.can_widgets = {}

        main = QVBoxLayout(self)
        main.setContentsMargins(12, 12, 12, 12)
        main.setSpacing(12)

        heading = QLabel("DEVICE CONNECTION")
        heading.setObjectName("Section")
        main.addWidget(heading)

        description = QLabel(
            "PEAK PCAN-USB DETECTION / CLASSIC CAN INTERFACE CONFIGURATION"
        )
        description.setObjectName("Dim")
        main.addWidget(description)

        # USB hardware summary
        usb_panel = HUDPanel("USB HARDWARE DETECTION  /  LSUSB")
        usb_row = QHBoxLayout()

        self.usb_led = self.create_led(COLORS["dead"])
        usb_row.addWidget(self.usb_led)

        self.usb_summary = QLabel("USB DEVICES: CHECKING...")
        self.usb_summary.setObjectName("Value")
        usb_row.addWidget(self.usb_summary, 1)

        self.usb_refresh_button = QPushButton("REFRESH USB")
        self.usb_refresh_button.clicked.connect(self.refresh_status)
        usb_row.addWidget(self.usb_refresh_button)

        usb_panel.add_layout(usb_row)

        self.usb_detail = QLabel(
            "Target adapter: PEAK PCAN-USB FD  |  USB ID 0c72:0012"
        )
        self.usb_detail.setObjectName("Dim")
        usb_panel.add_widget(self.usb_detail)
        main.addWidget(usb_panel)

        # Individual CAN status panels
        grid = QGridLayout()
        grid.setSpacing(12)
        grid.addWidget(self.create_can_panel("can0", "RIGHT ARM"), 0, 0)
        grid.addWidget(self.create_can_panel("can1", "LEFT ARM"), 0, 1)
        main.addLayout(grid)

        # Global connection action
        action_panel = HUDPanel("CAN COMMUNICATION SETUP")
        self.connect_button = QPushButton("CONNECT BOTH CAN INTERFACES")
        self.connect_button.setMinimumHeight(48)
        self.connect_button.setStyleSheet(
            f"color: {COLORS['cyan']};"
            f"border: 1px solid {COLORS['cyan']};"
            "font-size: 12px;"
        )
        self.connect_button.clicked.connect(self.connect_both_can)
        action_panel.add_widget(self.connect_button)

        self.connection_message = QLabel(
            "READY  |  CLASSIC CAN  |  1,000,000 bit/s"
        )
        self.connection_message.setObjectName("Dim")
        action_panel.add_widget(self.connection_message)
        main.addWidget(action_panel)

        legend = HUDPanel("STATUS INDICATOR LEGEND")
        legend.add_layout(self.create_legend_row(
            COLORS["green"], "GREEN", "PEAK USB adapter detected by lsusb; CAN not yet confirmed UP."
        ))
        legend.add_layout(self.create_legend_row(
            COLORS["blue"], "BLUE", "CAN interface configured as classic CAN at 1 Mbps and interface UP."
        ))
        legend.add_layout(self.create_legend_row(
            COLORS["dead"], "GRAY", "Target PEAK USB adapter not detected."
        ))
        main.add_widget(legend)

        note = QLabel(
            "NOTE: lsusb identifies the PEAK adapter model but cannot by itself map a "
            "specific USB adapter to can0 or can1. Blue indicates Linux interface state, "
            "not verified motor communication. This operation does not initialize motor zero."
        )
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {COLORS['orange']};")
        main.addWidget(note)

        main.addStretch()

        self.refresh_timer = QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh_status)
        self.refresh_timer.start(self.REFRESH_INTERVAL_MS)

        self.refresh_status()

    @staticmethod
    def create_led(color):
        led = QLabel()
        led.setFixedSize(15, 15)
        led.setStyleSheet(
            f"background-color: {color};"
            "border: 1px solid #AAB7C4;"
            "border-radius: 7px;"
        )
        return led

    @staticmethod
    def create_legend_row(color, name, description):
        row = QHBoxLayout()
        led = DevicePage.create_led(color)
        row.addWidget(led)

        name_label = QLabel(name)
        name_label.setMinimumWidth(55)
        name_label.setStyleSheet(f"color: {color}; font-weight: bold;")
        row.addWidget(name_label)

        desc = QLabel(description)
        desc.setObjectName("Dim")
        desc.setWordWrap(True)
        row.addWidget(desc, 1)
        return row

    def create_can_panel(self, interface, arm):
        panel = HUDPanel(f"{interface.upper()}  /  {arm}")

        top = QHBoxLayout()
        led = self.create_led(COLORS["dead"])
        top.addWidget(led)

        status = QLabel("USB NOT DETECTED")
        status.setObjectName("Value")
        status.setStyleSheet(f"color: {COLORS['dead']};")
        top.addWidget(status, 1)

        panel.add_layout(top)

        interface_label = QLabel("INTERFACE: NOT AVAILABLE")
        interface_label.setObjectName("Dim")
        panel.add_widget(interface_label)

        bitrate_label = QLabel("BITRATE: --")
        bitrate_label.setObjectName("Dim")
        panel.add_widget(bitrate_label)

        self.can_widgets[interface] = {
            "led": led,
            "status": status,
            "interface": interface_label,
            "bitrate": bitrate_label,
        }

        return panel

    def set_led(self, led, color):
        led.setStyleSheet(
            f"background-color: {color};"
            "border: 1px solid #AAB7C4;"
            "border-radius: 7px;"
        )

    def detect_peak_usb(self):
        lsusb_path = shutil.which("lsusb")
        if not lsusb_path:
            return None, "lsusb command not found"

        try:
            result = subprocess.run(
                [lsusb_path],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (subprocess.TimeoutExpired, OSError) as exc:
            return None, str(exc)

        if result.returncode != 0:
            return None, result.stderr.strip() or "lsusb failed"

        matches = [
            line.strip()
            for line in result.stdout.splitlines()
            if self.PEAK_USB_ID.lower() in line.lower()
        ]
        return len(matches), matches

    @staticmethod
    def inspect_can_interface(interface):
        ip_path = shutil.which("ip")
        if not ip_path:
            return {"exists": False, "up": False, "bitrate": None,
                    "error": "ip command not found"}

        try:
            result = subprocess.run(
                [ip_path, "-details", "-json", "link", "show", "dev", interface],
                capture_output=True,
                text=True,
                timeout=2.0,
                check=False,
            )
        except (subprocess.TimeoutExpired, OSError) as exc:
            return {"exists": False, "up": False, "bitrate": None,
                    "error": str(exc)}

        if result.returncode != 0:
            return {"exists": False, "up": False, "bitrate": None,
                    "error": result.stderr.strip() or "interface not found"}

        try:
            items = json.loads(result.stdout)
            if not items:
                raise ValueError("empty ip link response")
            item = items[0]
            flags = item.get("flags", [])
            linkinfo = item.get("linkinfo", {})
            info_data = linkinfo.get("info_data", {}) or {}
            kind = linkinfo.get("info_kind")
            bitrate = info_data.get("bitrate")
            is_up = "UP" in flags and kind == "can"
            return {
                "exists": True,
                "up": is_up,
                "bitrate": bitrate,
                "error": None,
            }
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            return {"exists": False, "up": False, "bitrate": None,
                    "error": f"cannot parse ip output: {exc}"}

    def refresh_status(self):
        usb_count, usb_info = self.detect_peak_usb()

        if usb_count is None:
            self.set_led(self.usb_led, COLORS["dead"])
            self.usb_summary.setText("USB DETECTION ERROR")
            self.usb_summary.setStyleSheet(f"color: {COLORS['orange']};")
            self.usb_detail.setText(str(usb_info))
        elif usb_count == 0:
            self.set_led(self.usb_led, COLORS["dead"])
            self.usb_summary.setText("PEAK USB: NOT DETECTED")
            self.usb_summary.setStyleSheet(f"color: {COLORS['dead']};")
            self.usb_detail.setText(
                f"No device with USB ID {self.PEAK_USB_ID} was found by lsusb."
            )
        else:
            self.set_led(self.usb_led, COLORS["green"])
            self.usb_summary.setText(f"PEAK USB DETECTED: {usb_count}")
            self.usb_summary.setStyleSheet(f"color: {COLORS['green']};")
            self.usb_detail.setText(" | ".join(usb_info))

        for interface in ("can0", "can1"):
            info = self.inspect_can_interface(interface)
            widgets = self.can_widgets[interface]

            if usb_count is None or usb_count == 0:
                color = COLORS["dead"]
                status_text = "USB NOT DETECTED"
            elif info["up"]:
                color = COLORS["blue"]
                status_text = "CAN INTERFACE UP"
            else:
                color = COLORS["green"]
                status_text = "USB DETECTED / CAN OFFLINE"

            self.set_led(widgets["led"], color)
            widgets["status"].setText(status_text)
            widgets["status"].setStyleSheet(
                f"color: {color}; font-size: 15px; font-weight: bold;"
            )

            if info["exists"]:
                widgets["interface"].setText(
                    f"INTERFACE: PRESENT  |  FLAGS: {'UP' if info['up'] else 'DOWN'}"
                )
                bitrate = info["bitrate"]
                widgets["bitrate"].setText(
                    f"BITRATE: {bitrate} bit/s" if bitrate is not None
                    else "BITRATE: NOT REPORTED"
                )
            else:
                widgets["interface"].setText(
                    f"INTERFACE: NOT AVAILABLE  |  {info['error']}"
                )
                widgets["bitrate"].setText("BITRATE: --")

    def connect_both_can(self):
        if self.can_process is not None and self.can_process.state() != QProcess.ProcessState.NotRunning:
            return

        usb_count, usb_info = self.detect_peak_usb()
        if usb_count is None or usb_count == 0:
            QMessageBox.warning(
                self,
                "PEAK USB NOT DETECTED",
                "lsusb에서 PEAK PCAN-USB FD (0c72:0012)를 찾지 못했습니다.\n"
                "USB 연결과 전원을 확인한 뒤 다시 시도하세요."
            )
            self.refresh_status()
            return

        password, accepted = QInputDialog.getText(
            self,
            "Administrator Authentication",
            "Linux sudo password:",
            QLineEdit.EchoMode.Password,
        )
        if not accepted:
            self.log_callback("CAN setup cancelled by user.")
            return

        # Commands are executed sequentially in one privileged shell.
        # Each return code is retained so a failed step is visible.
        script = r"""
set +e
ip link set can0 down
c00=$?
ip link set can0 type can bitrate 1000000
c01=$?
ip link set can0 up
c02=$?

ip link set can1 down
c10=$?
ip link set can1 type can bitrate 1000000
c11=$?
ip link set can1 up
c12=$?

echo "CAN0_RESULTS=$c00,$c01,$c02"
echo "CAN1_RESULTS=$c10,$c11,$c12"

if [ "$c00" -ne 0 ] || [ "$c01" -ne 0 ] || [ "$c02" -ne 0 ] || \
   [ "$c10" -ne 0 ] || [ "$c11" -ne 0 ] || [ "$c12" -ne 0 ]; then
    exit 1
fi
exit 0
"""

        self.connect_button.setEnabled(False)
        self.connect_button.setText("CONNECTING CAN0 + CAN1...")
        self.connection_message.setText(
            "EXECUTING CAN SETUP COMMANDS — PLEASE WAIT"
        )
        self.connection_message.setStyleSheet(f"color: {COLORS['orange']};")
        self.process_output = ""

        self.can_process = QProcess(self)
        self.can_process.setProcessChannelMode(
            QProcess.ProcessChannelMode.MergedChannels
        )
        self.can_process.readyReadStandardOutput.connect(self.read_process_output)
        self.can_process.finished.connect(self.on_can_process_finished)
        self.can_process.errorOccurred.connect(self.on_can_process_error)

        self.log_callback("Starting classic CAN setup: can0 + can1 at 1 Mbps.")
        self.can_process.start(
            "sudo",
            ["-S", "-p", "", "/bin/bash", "-c", script],
        )

        # Password is sent through stdin, never placed in command arguments or logs.
        self.can_process.started.connect(
            lambda: self.send_sudo_password(password)
        )

    def send_sudo_password(self, password):
        if self.can_process is not None:
            self.can_process.write((password + "\n").encode("utf-8"))
            self.can_process.closeWriteChannel()
        password = ""

    def read_process_output(self):
        if self.can_process is None:
            return
        chunk = bytes(self.can_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace"
        )
        self.process_output += chunk
        for line in chunk.splitlines():
            clean = line.strip()
            if clean:
                self.log_callback(f"CAN SETUP: {clean}")

    def on_can_process_finished(self, exit_code, exit_status):
        self.read_process_output()
        self.connect_button.setEnabled(True)
        self.connect_button.setText("CONNECT BOTH CAN INTERFACES")

        self.refresh_status()

        if exit_status == QProcess.ExitStatus.NormalExit and exit_code == 0:
            self.connection_message.setText(
                "CAN SETUP COMMANDS COMPLETED — VERIFY INTERFACE STATUS BELOW"
            )
            self.connection_message.setStyleSheet(
                f"color: {COLORS['blue']}; font-weight: bold;"
            )
            self.log_callback("CAN setup commands completed successfully.")
        else:
            self.connection_message.setText(
                f"CAN SETUP FAILED (exit code {exit_code}) — CHECK EVENT MONITOR"
            )
            self.connection_message.setStyleSheet(
                f"color: {COLORS['orange']}; font-weight: bold;"
            )
            self.log_callback(
                f"CAN setup failed (exit={exit_code}, status={exit_status})."
            )

        self.can_process = None

    def on_can_process_error(self, error):
        self.connect_button.setEnabled(True)
        self.connect_button.setText("CONNECT BOTH CAN INTERFACES")
        self.connection_message.setText(f"PROCESS ERROR: {error}")
        self.connection_message.setStyleSheet(f"color: {COLORS['red']};")
        self.log_callback(f"CAN setup process error: {error}")
        self.can_process = None


# ============================================================
# PAGE 02 - ROBOT CONTROL
# ============================================================

class RobotControlPage(PlaceholderPage):

    def __init__(self):
        super().__init__(
            "ROBOT CONTROL",
            "SIMULATION / REAL ROBOT / MOVEIT 2 / TRAJECTORY CONTROL"
        )

        grid = QGridLayout()
        modes = [
            ("SIMULATION", COLORS["cyan"]),
            ("REAL ROBOT", COLORS["orange"]),
        ]

        for i, (name, color) in enumerate(modes):
            panel = HUDPanel(name)
            button = QPushButton(f"START {name}")
            button.setMinimumHeight(45)
            button.setStyleSheet(
                f"color: {color}; border: 1px solid {color};"
            )
            panel.add_widget(button)
            panel.add_widget(QLabel("LAUNCH NOT CONNECTED"))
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
            "LEFT ARM", "RIGHT ARM", "LEFT TCP",
            "RIGHT TCP", "CAN COMMUNICATION", "MOTOR DIAGNOSTICS",
        ]:
            panel = HUDPanel(title)
            value = QLabel("--")
            value.setObjectName("Value")
            panel.add_widget(value)
            panel.add_widget(QLabel("WAITING FOR ROS DATA"))
            grid.addWidget(panel, grid.count() // 2, grid.count() % 2)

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
            "CAN CONFIGURATION", "JOINT LIMITS", "MOTION PARAMETERS",
            "TCP CONFIGURATION", "SERVO PARAMETERS", "PLAYBACK PARAMETERS",
        ]:
            panel = HUDPanel(title)
            panel.add_widget(QLabel("CONFIGURATION NOT LOADED"))
            panel.add_widget(QPushButton("OPEN SETTINGS"))
            grid.addWidget(panel, grid.count() // 2, grid.count() % 2)

        self.layout().addLayout(grid)


# ============================================================
# MAIN WINDOW
# ============================================================

class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("OPENARMX ROBOT CONTROL STATION")
        self.resize(1440, 900)
        self.init_ui()
        self.start_clock()

    def init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)

        main = QVBoxLayout(central)
        main.setContentsMargins(10, 10, 10, 8)
        main.setSpacing(8)

        main.addWidget(self.create_header())

        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)

        self.device_page = DevicePage(log_callback=self.write_log)
        self.tabs.addTab(self.device_page, "01  DEVICE CONNECTION")
        self.tabs.addTab(RobotControlPage(), "02  ROBOT CONTROL")
        self.tabs.addTab(RobotStatusPage(), "03  ROBOT STATUS")
        self.tabs.addTab(ParametersPage(), "04  PARAMETERS")

        main.addWidget(self.tabs, 1)
        main.addWidget(self.create_console())
        main.addWidget(self.create_status_bar())

    def create_header(self):
        panel = QFrame()
        panel.setObjectName("Panel")
        layout = QHBoxLayout(panel)
        layout.setContentsMargins(15, 10, 15, 10)

        brand = QVBoxLayout()
        title = QLabel("OPENARMX")
        title.setObjectName("Brand")
        subtitle = QLabel("ROBOT CONTROL STATION")
        subtitle.setObjectName("BrandSub")
        brand.addWidget(title)
        brand.addWidget(subtitle)
        layout.addLayout(brand)
        layout.addStretch()

        system = QVBoxLayout()
        self.clock_label = QLabel("--:--:--")
        self.clock_label.setObjectName("Value")
        self.system_label = QLabel("SYSTEM STANDBY")
        self.system_label.setObjectName("Dim")
        system.addWidget(
            self.clock_label, alignment=Qt.AlignmentFlag.AlignRight
        )
        system.addWidget(
            self.system_label, alignment=Qt.AlignmentFlag.AlignRight
        )
        layout.addLayout(system)
        return panel

    def create_console(self):
        panel = HUDPanel("SYSTEM EVENT MONITOR")
        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumHeight(105)
        panel.add_widget(self.console)
        self.write_log("OPENARMX CONTROL STATION INITIALIZED")
        self.write_log("WAITING FOR HARDWARE CONNECTION")
        return panel

    def write_log(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        if hasattr(self, "console"):
            self.console.appendPlainText(f"[{timestamp}] {message}")

    def create_status_bar(self):
        panel = QFrame()
        panel.setObjectName("Panel")
        layout = QHBoxLayout(panel)
        layout.setContentsMargins(10, 5, 10, 5)

        statuses = [
            "ROS2: STANDBY",
            "CAN0: MONITORED IN DEVICE PAGE",
            "CAN1: MONITORED IN DEVICE PAGE",
            "LEFT ARM: STANDBY",
            "RIGHT ARM: STANDBY",
        ]
        for item in statuses:
            label = QLabel(item)
            label.setObjectName("Dim")
            layout.addWidget(label)
            layout.addStretch()
        return panel

    def start_clock(self):
        timer = QTimer(self)
        timer.timeout.connect(self.update_clock)
        timer.start(1000)
        self.clock_timer = timer
        self.update_clock()

    def update_clock(self):
        self.clock_label.setText(
            datetime.now().strftime("%Y-%m-%d  %H:%M:%S")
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

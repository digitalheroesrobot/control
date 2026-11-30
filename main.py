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

import csv
import json
import math
import os
import queue
import re
import shlex
import time

# Clear inherited ROS network overrides once at application startup so every
# child process launched by any page uses the user's normal ROS 2 defaults.
os.environ.pop("ROS_DOMAIN_ID", None)
os.environ.pop("ROS_LOCALHOST_ONLY", None)

# Do not force ROS_DOMAIN_ID or ROS_LOCALHOST_ONLY.
# ROS 2 processes inherit the user's normal ROS environment.

import signal
import shutil
import subprocess
import sys
import threading
from datetime import datetime
from pathlib import Path

from PySide6.QtWidgets import QScrollArea

from PySide6.QtCore import Qt, QTimer, QProcess, QUrl
from PySide6.QtGui import QColor, QDesktopServices, QTextCursor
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
    QMessageBox,
    QDoubleSpinBox,
    QComboBox,
    QFileDialog,
    QProgressBar,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QAbstractItemView,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QSpinBox,
    QProgressDialog,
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
        self.heading = heading
        self.layout.addWidget(heading)

    def add_widget(self, widget):
        self.layout.addWidget(widget)

    def add_layout(self, layout):
        self.layout.addLayout(layout)


# ============================================================
# COMMON PLACEHOLDER
# ============================================================

class EmbeddedTerminal(QPlainTextEdit):
    """Read-only terminal-style output panel embedded in the Control Station."""

    def __init__(self, parent=None, max_blocks=3000):
        super().__init__(parent)
        self.setReadOnly(True)
        self.setMaximumBlockCount(max_blocks)
        self.setObjectName("EmbeddedTerminal")
        self.setPlaceholderText("Process output will appear here...")
        self.setStyleSheet(
            "QPlainTextEdit { background:#05080C; color:#B9D4DF; "
            "border:1px solid #20303D; font-family:monospace; font-size:11px; }"
        )

    def append_output(self, text):
        if text:
            self.moveCursor(QTextCursor.MoveOperation.End)
            self.insertPlainText(str(text))
            self.moveCursor(QTextCursor.MoveOperation.End)


def start_embedded_command(parent, command, working_directory, terminal, title):
    """Start a command in its own process group and stream output into the UI."""
    process = QProcess(parent)
    process.setWorkingDirectory(str(Path(working_directory).expanduser()))
    process.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
    process.readyReadStandardOutput.connect(
        lambda p=process, t=terminal, n=title:
            t.append_output(f"\n[{n}] " + bytes(p.readAllStandardOutput()).decode("utf-8", errors="replace"))
    )
    process.started.connect(lambda t=terminal, n=title: t.append_output(f"\n===== {n}: STARTED (PID {process.processId()}) =====\n"))
    process.finished.connect(
        lambda code, status, t=terminal, n=title:
            t.append_output(f"\n===== {n}: EXIT {code} / {status} =====\n")
    )
    process.errorOccurred.connect(
        lambda error, t=terminal, n=title:
            t.append_output(f"\n===== {n}: PROCESS ERROR {error} =====\n")
    )
    return process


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
# PROCESS GROUP / LEGACY SESSION CLEANUP HELPERS
# ============================================================

def read_terminal_pid(pid_path):
    try:
        pid = int(Path(pid_path).read_text(encoding="utf-8").strip())
        return pid if pid > 1 else None
    except (OSError, ValueError, TypeError):
        return None


def read_terminal_wrapper_pid(pid_path):
    if not pid_path:
        return None
    path = Path(pid_path)
    wrapper_path = path.with_name(path.stem + ".wrapper.pid")
    wrapper_pid = read_terminal_pid(wrapper_path)
    if wrapper_pid is None:
        return None

    # Refuse to signal a stale/reused PID unless /proc confirms that it is
    # still running this exact generated wrapper script.
    runner_path = path.with_suffix(".sh")
    try:
        command_line = Path(f"/proc/{wrapper_pid}/cmdline").read_bytes()
    except OSError:
        return None
    if str(runner_path).encode("utf-8") not in command_line:
        return None
    return wrapper_pid


def stop_terminal_wrapper(wrapper_pid, graceful_seconds=7.0):
    """Ask the terminal wrapper to exit; its EXIT trap stops its child group."""
    if wrapper_pid is None or int(wrapper_pid) <= 1:
        return True
    try:
        os.kill(int(wrapper_pid), signal.SIGTERM)
    except ProcessLookupError:
        return True
    deadline = time.monotonic() + graceful_seconds
    while time.monotonic() < deadline:
        try:
            os.kill(int(wrapper_pid), 0)
        except ProcessLookupError:
            return True
        time.sleep(0.05)
    # Last resort for a stuck wrapper. The caller should have signalled the
    # command PGID first whenever it was available.
    try:
        os.kill(int(wrapper_pid), signal.SIGKILL)
    except ProcessLookupError:
        pass
    return False


def terminal_process_group_exists(pgid):
    if pgid is None or int(pgid) <= 1:
        return False
    try:
        os.killpg(int(pgid), 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def stop_terminal_process_group(pgid, graceful_seconds=5.0):
    if pgid is None or int(pgid) <= 1:
        return True
    try:
        os.killpg(int(pgid), signal.SIGINT)
    except ProcessLookupError:
        return True
    deadline = time.monotonic() + graceful_seconds
    while time.monotonic() < deadline:
        if not terminal_process_group_exists(pgid):
            return True
        time.sleep(0.05)
    try:
        os.killpg(int(pgid), signal.SIGTERM)
    except ProcessLookupError:
        return True
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if not terminal_process_group_exists(pgid):
            return True
        time.sleep(0.05)
    try:
        os.killpg(int(pgid), signal.SIGKILL)
    except ProcessLookupError:
        pass
    return not terminal_process_group_exists(pgid)



# Persistent ownership registry for ROS process groups started by this Control Station.
# It intentionally never scans or terminates unrelated ROS/RViz processes.
def _current_process_ancestors():
    """PIDs belonging to this Control Station's own parent chain."""
    protected = {os.getpid()}
    pid = os.getpid()
    while pid > 1:
        try:
            status = Path(f"/proc/{pid}/status").read_text(encoding="utf-8")
            match = re.search(r"^PPid:\\s+(\\d+)", status, re.MULTILINE)
            if not match:
                break
            pid = int(match.group(1))
            protected.add(pid)
        except (OSError, ValueError):
            break
    return protected


def _is_ros_or_rviz_process(pid, protected_pids):
    """Identify ROS 2/RViz processes by their live process environment/command."""
    if pid in protected_pids:
        return False
    proc = Path(f"/proc/{pid}")
    try:
        raw_cmd = (proc / "cmdline").read_bytes()
        cmd = raw_cmd.replace(b"\\0", b" ").decode("utf-8", errors="replace").strip()
        if not cmd:
            return False
        exe = Path(f"/proc/{pid}/comm").read_text(encoding="utf-8").strip().lower()
        # Never terminate shells, terminals, or desktop infrastructure merely
        # because their environment was sourced from a ROS setup file.
        shell_or_terminal = {
            "bash", "sh", "zsh", "fish", "gnome-terminal-", "gnome-terminal",
            "konsole", "xterm", "ptyxis", "code", "gnome-shell"
        }
        cmd_lower = cmd.lower()
        explicit_ros_command = any(token in cmd_lower for token in (
            "ros2 ", "/ros2", "rviz", "move_group", "robot_state_publisher",
            "joint_state_publisher", "component_container", "rosbag"
        ))
        if exe in shell_or_terminal and not explicit_ros_command:
            return False
        env = (proc / "environ").read_bytes().split(b"\\0")
        env_map = {}
        for item in env:
            if b"=" in item:
                key, value = item.split(b"=", 1)
                env_map[key] = value
        ros_env = (
            env_map.get(b"ROS_VERSION") == b"2"
            or b"AMENT_PREFIX_PATH" in env_map
            or b"RMW_IMPLEMENTATION" in env_map
        )
        return ros_env or explicit_ros_command
    except (OSError, PermissionError):
        return False


def cleanup_all_ros_rviz_processes():
    """At application startup, stop ROS/RViz processes for this logged-in user."""
    protected = _current_process_ancestors()
    targets = []
    try:
        proc_entries = list(Path("/proc").iterdir())
    except OSError as exc:
        return False, [f"Cannot inspect /proc for ROS startup cleanup: {exc}"]

    for entry in proc_entries:
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if _is_ros_or_rviz_process(pid, protected):
            targets.append(pid)

    stopped = []
    failed = []
    # Send SIGINT first so ROS launch files can shut down their child nodes cleanly.
    for pid in targets:
        try:
            os.kill(pid, signal.SIGINT)
            stopped.append(pid)
        except ProcessLookupError:
            pass
        except PermissionError:
            failed.append(pid)

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        alive = []
        for pid in stopped:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except ProcessLookupError:
                pass
            except PermissionError:
                alive.append(pid)
        stopped = alive
        if not stopped:
            break
        time.sleep(0.1)

    for pid in list(stopped):
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            stopped.remove(pid)
        except PermissionError:
            failed.append(pid)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        alive = []
        for pid in stopped:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except ProcessLookupError:
                pass
            except PermissionError:
                alive.append(pid)
        stopped = alive
        if not stopped:
            break
        time.sleep(0.1)

    # Force termination only for the same remaining ROS/RViz PIDs identified above.
    for pid in list(stopped):
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            stopped.remove(pid)
        except PermissionError:
            failed.append(pid)
    if stopped:
        time.sleep(0.2)

    # Also explicitly stop the ROS 2 CLI daemon, which is not necessarily
    # associated with an active launch process.
    daemon_result = "ROS 2 CLI daemon stop command was unavailable."
    ros2_cli = shutil.which("ros2")
    if ros2_cli:
        try:
            result = subprocess.run(
                [ros2_cli, "daemon", "stop"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=8,
                check=False
            )
            daemon_result = (
                "ROS 2 CLI daemon stopped."
                if result.returncode == 0
                else f"ROS 2 CLI daemon stop returned {result.returncode}: {result.stdout.strip()}"
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            daemon_result = f"ROS 2 CLI daemon stop failed: {exc}"

    # Recheck any targets that survived SIGKILL (usually permission boundaries).
    remaining = []
    for pid in stopped:
        try:
            os.kill(pid, 0)
            remaining.append(pid)
        except ProcessLookupError:
            pass
        except PermissionError:
            remaining.append(pid)
    failed.extend(remaining)
    details = [f"Stopped {len(targets) - len(failed)} ROS/RViz process(es).", daemon_result]
    if failed:
        details.append("Could not stop process PID(s): " + ", ".join(map(str, sorted(set(failed)))))
        return False, details
    return True, details


# ============================================================
# PAGE 01 - DEVICE CONNECTION
# ============================================================

class DevicePage(QWidget):
    PEAK_USB_ID = "0c72:0012"
    REQUIRED_USB_COUNT = 2
    CAN_BITRATE = 1000000

    def __init__(self, log_callback=None):
        super().__init__()
        self.log_callback = log_callback or (lambda message: None)
        self.can_process = None
        self.can_pid_file = None
        self.can_exit_file = None
        self.can_widgets = {}
        self.motor_process = None
        self.motor_pid_file = None
        self.motor_manager_process = None
        self.motor_manager_pid_file = None

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        content = QWidget()
        main = QVBoxLayout(content)
        main.setContentsMargins(12, 12, 12, 12)
        main.setSpacing(10)
        scroll.setWidget(content)
        outer.addWidget(scroll)

        heading = QLabel("DEVICE CONNECTION")
        heading.setObjectName("Section")
        main.addWidget(heading)

        description = QLabel(
            "DUAL PEAK PCAN-USB FD  /  CLASSIC CAN 1 Mbps  /  CAN0 RIGHT · CAN1 LEFT"
        )
        description.setObjectName("Dim")
        main.addWidget(description)

        usb_panel = HUDPanel("USB HARDWARE CHECK")
        usb_row = QHBoxLayout()
        self.usb_summary = QLabel("WAITING FOR CONNECTION COMMAND")
        self.usb_summary.setObjectName("Value")
        usb_row.addWidget(self.usb_summary, 1)
        usb_panel.add_layout(usb_row)
        self.usb_detail = QLabel(
            "Required: 2 × PEAK PCAN-USB FD (USB ID 0c72:0012)"
        )
        self.usb_detail.setObjectName("Dim")
        usb_panel.add_widget(self.usb_detail)
        main.addWidget(usb_panel)

        can_grid = QGridLayout()
        can_grid.setSpacing(12)
        can_grid.addWidget(self.create_can_panel("can0", "RIGHT ARM"), 0, 0)
        can_grid.addWidget(self.create_can_panel("can1", "LEFT ARM"), 0, 1)
        main.addLayout(can_grid)

        action_panel = HUDPanel("CONNECTION CONTROL")
        self.connect_button = QPushButton("CONNECT BOTH CAN INTERFACES")
        self.connect_button.setMinimumHeight(48)
        self.connect_button.setStyleSheet(
            f"color: {COLORS['cyan']}; border: 1px solid {COLORS['cyan']};"
            "font-size: 12px;"
        )
        self.connect_button.clicked.connect(self.connect_both_can)
        action_panel.add_widget(self.connect_button)

        self.connection_message = QLabel("STANDBY — PRESS CONNECT")
        self.connection_message.setObjectName("Dim")
        action_panel.add_widget(self.connection_message)
        main.addWidget(action_panel)

        # Launch the original motor dashboard as a separate application.
        self.motor_button = QPushButton("OPEN MOTOR CALIBRATION")
        self.motor_button.setMinimumHeight(46)
        self.motor_button.setStyleSheet(
            f"color: {COLORS['cyan']}; border: 1px solid {COLORS['cyan']};"
            "font-size: 12px;"
        )
        self.motor_button.clicked.connect(self.open_motor_calibration)

        # Launch the standalone OpenArmX Motor Manager using its dedicated
        # Miniconda environment, with PYTHONPATH explicitly removed.
        self.motor_manager_button = QPushButton("MOTOR MANAGER")
        self.motor_manager_button.setMinimumHeight(46)
        self.motor_manager_button.setStyleSheet(
            f"color: {COLORS['green']}; border: 1px solid {COLORS['green']};"
            "font-size: 12px;"
        )
        self.motor_manager_button.clicked.connect(self.open_motor_manager)

        # Keep both launcher buttons on the same horizontal row.
        motor_button_row = QHBoxLayout()
        motor_button_row.setSpacing(10)
        motor_button_row.addWidget(self.motor_button, 1)
        motor_button_row.addWidget(self.motor_manager_button, 1)
        main.addLayout(motor_button_row)

        device_terminal_panel = HUDPanel("INTEGRATED DEVICE TERMINAL")
        self.terminal_output = EmbeddedTerminal(self)
        self.terminal_output.setMinimumHeight(150)
        device_terminal_panel.add_widget(self.terminal_output)
        main.addWidget(device_terminal_panel)

        # USB presence is polled continuously: green = both adapters detected.
        # Blue = Linux CAN interfaces configured as classic CAN at 1 Mbps and UP.
        self.refresh_timer = QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh_status)
        self.refresh_timer.start(2000)
        self.refresh_status()

    def write_terminal(self, message):
        self.log_callback(str(message))
        self.terminal_output.append_output(f"[DEVICE CONNECTION] {message}\n")
        print(f"[DEVICE CONNECTION] {message}", flush=True)

    def open_motor_calibration(self):
        script_path = Path(__file__).resolve().with_name("motor_calibration.py")
        if not script_path.is_file():
            QMessageBox.critical(
                self,
                "Motor Calibration Not Found",
                f"Cannot find the dashboard file:\n{script_path}"
            )
            self.write_terminal("ERROR: motor_calibration.py was not found.")
            return

        if self.motor_process is not None and self.motor_process.state() != QProcess.ProcessState.NotRunning:
            self.write_terminal("Motor calibration dashboard is already running.")
            return

        try:
            command = f"exec {shlex.quote(sys.executable)} {shlex.quote(str(script_path))}"
            self.motor_process = start_embedded_command(
                self, command, script_path.parent, self.terminal_output, "MOTOR CALIBRATION"
            )
            self.motor_process.start("setsid", ["bash", "-lc", command])
            self.write_terminal(
                f"Motor calibration dashboard launched as a managed child process (PID {self.motor_process.processId()})."
            )
        except Exception as exc:
            self.write_terminal(f"ERROR launching motor calibration dashboard: {exc}")
            QMessageBox.critical(
                self,
                "Motor Calibration Launch Error",
                str(exc)
            )

    def open_motor_manager(self):
        manager_dir = Path.home() / "openarmx_ws" / "src" / "openarmx_motor_manager"
        python_exe = Path.home() / "miniconda3" / "envs" / "motor" / "bin" / "python"
        script_path = manager_dir / "GUI_MultiRobot.py"

        if not python_exe.is_file():
            QMessageBox.critical(
                self,
                "Motor Manager Python Not Found",
                f"Cannot find the requested Python interpreter:\n{python_exe}"
            )
            self.write_terminal(f"ERROR: Motor Manager Python not found: {python_exe}")
            return

        if not script_path.is_file():
            QMessageBox.critical(
                self,
                "Motor Manager Not Found",
                f"Cannot find the Motor Manager script:\n{script_path}"
            )
            self.write_terminal(f"ERROR: GUI_MultiRobot.py not found: {script_path}")
            return

        if self.motor_manager_process is not None and self.motor_manager_process.state() != QProcess.ProcessState.NotRunning:
            self.write_terminal("Motor Manager is already running.")
            return

        try:
            command = f"unset PYTHONPATH && exec {shlex.quote(str(python_exe))} {shlex.quote(str(script_path))}"
            self.motor_manager_process = start_embedded_command(
                self, command, manager_dir, self.terminal_output, "MOTOR MANAGER"
            )
            self.motor_manager_process.start("setsid", ["bash", "-lc", command])
            self.write_terminal(
                f"Motor Manager launched as a managed child process (PID {self.motor_manager_process.processId()})."
            )
        except Exception as exc:
            self.write_terminal(f"ERROR launching Motor Manager: {exc}")
            QMessageBox.critical(
                self,
                "Motor Manager Launch Error",
                str(exc)
            )

    @staticmethod
    def create_led(color):
        led = QLabel()
        led.setFixedSize(18, 18)
        led.setStyleSheet(
            f"background-color: {color};"
            "border: 1px solid #AAB7C4; border-radius: 9px;"
        )
        return led

    def set_led(self, led, color):
        led.setStyleSheet(
            f"background-color: {color};"
            "border: 1px solid #AAB7C4; border-radius: 9px;"
        )

    def create_can_panel(self, interface, arm):
        panel = HUDPanel(f"{interface.upper()}  /  {arm}")
        row = QHBoxLayout()
        led = self.create_led(COLORS["dead"])
        row.addWidget(led)

        status = QLabel("NOT CONNECTED")
        status.setStyleSheet(
            f"color: {COLORS['dim']}; font-size: 16px; font-weight: bold;"
        )
        row.addWidget(status, 1)
        panel.add_layout(row)

        detail = QLabel("WAITING FOR CONNECTION")
        detail.setObjectName("Dim")
        panel.add_widget(detail)

        self.can_widgets[interface] = {
            "led": led,
            "status": status,
            "detail": detail,
        }
        return panel

    def detect_peak_usb(self):
        lsusb_path = shutil.which("lsusb")
        if not lsusb_path:
            return None, "lsusb command not found (install usbutils)"

        try:
            result = subprocess.run(
                [lsusb_path], capture_output=True, text=True,
                timeout=3.0, check=False
            )
        except (subprocess.TimeoutExpired, OSError) as exc:
            return None, str(exc)

        if result.returncode != 0:
            return None, result.stderr.strip() or "lsusb failed"

        matches = [
            line.strip() for line in result.stdout.splitlines()
            if self.PEAK_USB_ID.lower() in line.lower()
        ]
        return len(matches), matches

    @staticmethod
    def inspect_can_interface(interface):
        """Inspect CAN state with JSON parsing and iproute2 text fallback."""
        ip_path = shutil.which("ip")
        if not ip_path:
            return {"exists": False, "up": False, "lower_up": False,
                    "kind": None, "bitrate": None, "can_state": None,
                    "tx_errors": None, "rx_errors": None,
                    "error": "ip command not found"}
        try:
            result = subprocess.run(
                [ip_path, "-details", "-json", "link", "show", "dev", interface],
                capture_output=True, text=True, timeout=3.0, check=False
            )
            if result.returncode != 0:
                return {"exists": False, "up": False, "lower_up": False,
                        "kind": None, "bitrate": None, "can_state": None,
                        "tx_errors": None, "rx_errors": None,
                        "error": result.stderr.strip() or "interface not found"}

            items = json.loads(result.stdout)
            if not items:
                raise ValueError("empty ip link JSON response")
            item = items[0]
            linkinfo = item.get("linkinfo", {}) or {}
            info_data = linkinfo.get("info_data", {}) or {}
            kind = linkinfo.get("info_kind")
            flags = item.get("flags", []) or []
            operstate = str(item.get("operstate", "")).upper()
            bitrate = info_data.get("bitrate")
            can_state = info_data.get("state") or info_data.get("can_state")
            berr = info_data.get("berr_counter", {}) or {}
            tx_errors, rx_errors = berr.get("tx"), berr.get("rx")
            is_up = "UP" in flags or operstate == "UP"
            lower_up = "LOWER_UP" in flags

            if kind == "can" and (bitrate is None or can_state is None):
                text_result = subprocess.run(
                    [ip_path, "-details", "link", "show", "dev", interface],
                    capture_output=True, text=True, timeout=3.0, check=False
                )
                if text_result.returncode == 0:
                    output = text_result.stdout
                    m = re.search(r"\bbitrate\s+(\d+)", output)
                    if bitrate is None and m:
                        bitrate = int(m.group(1))
                    m = re.search(r"\bcan state\s+([A-Z-]+)", output, re.IGNORECASE)
                    if can_state is None and m:
                        can_state = m.group(1).upper()
                    m = re.search(
                        r"berr-counter\s+tx\s+(\d+)\s+rx\s+(\d+)",
                        output, re.IGNORECASE
                    )
                    if m:
                        tx_errors, rx_errors = int(m.group(1)), int(m.group(2))
                    if not lower_up and output.splitlines():
                        lower_up = "LOWER_UP" in output.splitlines()[0]

            return {
                "exists": True, "up": is_up and kind == "can",
                "lower_up": lower_up, "kind": kind,
                "bitrate": int(bitrate) if bitrate is not None else None,
                "can_state": can_state, "tx_errors": tx_errors,
                "rx_errors": rx_errors, "error": None
            }
        except (ValueError, TypeError, json.JSONDecodeError,
                subprocess.TimeoutExpired, OSError) as exc:
            return {"exists": False, "up": False, "lower_up": False,
                    "kind": None, "bitrate": None, "can_state": None,
                    "tx_errors": None, "rx_errors": None,
                    "error": f"cannot inspect CAN interface: {exc}"}

    def set_can_display(self, interface, connected, detail, usb_present=False):
        widgets = self.can_widgets[interface]
        if connected:
            color = COLORS["blue"]
            status_text = f"{interface.upper()} CAN LINK UP"
        elif usb_present:
            color = COLORS["green"]
            status_text = "USB DETECTED — CAN NOT CONFIGURED"
        else:
            color = COLORS["dead"]
            status_text = f"{interface.upper()} NOT CONNECTED"

        self.set_led(widgets["led"], color)
        widgets["status"].setText(status_text)
        widgets["status"].setStyleSheet(
            f"color: {color}; font-size: 14px; font-weight: bold;"
        )
        widgets["detail"].setText(detail)

    def refresh_status(self):
        usb_count, usb_info = self.detect_peak_usb()
        if usb_count is None:
            self.usb_summary.setText("USB CHECK ERROR")
            self.usb_summary.setStyleSheet(f"color: {COLORS['orange']};")
            self.usb_detail.setText(str(usb_info))
            for interface in ("can0", "can1"):
                self.set_can_display(
                    interface, False, "USB DETECTION ERROR", usb_present=False
                )
            return

        usb_present = usb_count >= self.REQUIRED_USB_COUNT
        if usb_present:
            self.usb_summary.setText(
                f"USB CHECK PASSED — {usb_count} PEAK ADAPTERS DETECTED"
            )
            self.usb_summary.setStyleSheet(f"color: {COLORS['green']};")
            self.usb_detail.setText(" | ".join(usb_info))
        else:
            self.usb_summary.setText(
                f"USB NOT READY — FOUND {usb_count} / REQUIRED {self.REQUIRED_USB_COUNT}"
            )
            self.usb_summary.setStyleSheet(f"color: {COLORS['orange']};")
            self.usb_detail.setText(
                "Detected: " + (" | ".join(usb_info) if usb_info else "No PEAK adapter found")
            )

        for interface in ("can0", "can1"):
            info = self.inspect_can_interface(interface)
            can_link_up = (
                usb_present and info["exists"] and info["up"] and
                info["kind"] == "can" and
                info["bitrate"] == self.CAN_BITRATE
            )
            if can_link_up:
                detail = "CLASSIC CAN  |  1,000,000 bit/s  |  LINK UP"
            elif usb_present:
                detail = info["error"] or (
                    f"KIND={info['kind']}  UP={info['up']}  "
                    f"BITRATE={info['bitrate']}"
                )
            else:
                detail = "BOTH PEAK USB ADAPTERS REQUIRED"
            self.set_can_display(
                interface, can_link_up, detail, usb_present=usb_present
            )

    def connect_both_can(self):
        if self.can_process is not None and self.can_process.state() != QProcess.ProcessState.NotRunning:
            return

        self.set_can_display("can0", False, "CONNECTION SEQUENCE IN PROGRESS", usb_present=True)
        self.set_can_display("can1", False, "CONNECTION SEQUENCE IN PROGRESS", usb_present=True)

        usb_count, usb_info = self.detect_peak_usb()
        if usb_count is None:
            self.usb_summary.setText("USB CHECK ERROR")
            self.usb_summary.setStyleSheet(f"color: {COLORS['red']};")
            self.usb_detail.setText(str(usb_info))
            QMessageBox.warning(self, "USB CHECK ERROR", str(usb_info))
            return

        self.usb_summary.setText(f"USB ADAPTERS DETECTED: {usb_count}")
        self.usb_summary.setStyleSheet(f"color: {COLORS['green'] if usb_count >= 2 else COLORS['red']};")
        self.usb_detail.setText(" | ".join(usb_info) if usb_info else "No PEAK adapters found.")

        if usb_count < self.REQUIRED_USB_COUNT:
            message = (
                f"USB CHECK FAILED: found {usb_count}, "
                f"but {self.REQUIRED_USB_COUNT} PEAK adapters are required."
            )
            self.usb_detail.setText(message)
            self.connection_message.setText("USB CHECK FAILED — CAN COMMANDS NOT RUN")
            self.connection_message.setStyleSheet(f"color: {COLORS['red']};")
            self.set_can_display("can0", False, "USB CHECK FAILED", usb_present=False)
            self.set_can_display("can1", False, "USB CHECK FAILED", usb_present=False)
            QMessageBox.warning(self, "PEAK USB CHECK FAILED", message)
            return

        script = r"""
set +e
echo "=== CONFIGURE CAN0 (RIGHT ARM) ==="
sudo -v || exit 90
echo "$ sudo ip link set can0 down"
sudo ip link set can0 down
c00=$?
echo "exit_code=$c00"
echo "$ sudo ip link set can0 type can bitrate 1000000"
sudo ip link set can0 type can bitrate 1000000
c01=$?
echo "exit_code=$c01"
echo "$ sudo ip link set can0 up"
sudo ip link set can0 up
c02=$?
echo "exit_code=$c02"

echo "=== CONFIGURE CAN1 (LEFT ARM) ==="
echo "$ sudo ip link set can1 down"
sudo ip link set can1 down
c10=$?
echo "exit_code=$c10"
echo "$ sudo ip link set can1 type can bitrate 1000000"
sudo ip link set can1 type can bitrate 1000000
c11=$?
echo "exit_code=$c11"
echo "$ sudo ip link set can1 up"
sudo ip link set can1 up
c12=$?
echo "exit_code=$c12"

echo "CAN0_RESULTS=$c00,$c01,$c02"
echo "CAN1_RESULTS=$c10,$c11,$c12"
if [ "$c00" -ne 0 ] || [ "$c01" -ne 0 ] || [ "$c02" -ne 0 ] || \
   [ "$c10" -ne 0 ] || [ "$c11" -ne 0 ] || [ "$c12" -ne 0 ]; then
    exit 1
fi
exit 0
"""

        try:
            pkexec = shutil.which("pkexec")
            if not pkexec:
                raise RuntimeError("pkexec is required for the graphical administrator authorization dialog.")
            privileged_script = script.replace("sudo -v || exit 90", "true")
            privileged_script = privileged_script.replace("sudo ip link", "ip link")
            command = f"{shlex.quote(pkexec)} bash -lc {shlex.quote(privileged_script)}"

            self.connect_button.setEnabled(False)
            self.connect_button.setText("CAN SETUP RUNNING...")
            self.connection_message.setText("WAITING FOR ADMINISTRATOR AUTHORIZATION")
            self.connection_message.setStyleSheet(f"color: {COLORS['orange']};")
            self.can_process = start_embedded_command(
                self, command, Path.home(), self.terminal_output, "CAN INTERFACE SETUP"
            )
            self.can_process.finished.connect(self.on_can_process_finished)
            self.can_process.errorOccurred.connect(self.on_can_process_error)
            self.can_process.start("setsid", ["bash", "-lc", command])
        except Exception as exc:
            self.connect_button.setEnabled(True)
            self.connect_button.setText("CONNECT BOTH CAN INTERFACES")
            self.connection_message.setText(f"TERMINAL LAUNCH FAILED: {exc}")
            self.connection_message.setStyleSheet(f"color: {COLORS['red']};")
            self.can_process = None
            QMessageBox.critical(self, "CAN Terminal Launch Failed", str(exc))

    def on_can_process_finished(self, terminal_exit_code, exit_status):
        self.connect_button.setEnabled(True)
        self.connect_button.setText("CONNECT BOTH CAN INTERFACES")

        command_exit_code = None
        if self.can_exit_file is not None:
            try:
                command_exit_code = int(
                    Path(self.can_exit_file).read_text(encoding="utf-8").strip()
                )
            except (OSError, ValueError):
                command_exit_code = None
        if command_exit_code is None:
            command_exit_code = terminal_exit_code if exit_status == QProcess.ExitStatus.NormalExit else 130

        usb_count, _ = self.detect_peak_usb()
        results = {
            interface: self.inspect_can_interface(interface)
            for interface in ("can0", "can1")
        }
        all_connected = usb_count is not None and usb_count >= self.REQUIRED_USB_COUNT
        for interface, info in results.items():
            connected = (
                all_connected and info["exists"] and info["up"] and
                info["kind"] == "can" and
                info["bitrate"] == self.CAN_BITRATE
            )
            detail = (
                f"CLASSIC CAN  |  {info['bitrate']:,} bit/s  |  "
                f"LOWER_UP={info['lower_up']}  |  STATE={info['can_state'] or 'UNKNOWN'}"
                if connected else
                (info["error"] or
                 f"KIND={info['kind']}  UP={info['up']}  "
                 f"LOWER_UP={info['lower_up']}  BITRATE={info['bitrate']}")
            )
            self.set_can_display(interface, connected, detail, usb_present=all_connected)

        success = (
            command_exit_code == 0 and all_connected and
            all(
                info["exists"] and info["up"] and
                info["kind"] == "can" and
                info["bitrate"] == self.CAN_BITRATE
                for info in results.values()
            )
        )

        if success:
            self.connection_message.setText(
                "BOTH CAN INTERFACES UP — MOTOR COMMUNICATION NOT VERIFIED"
            )
            self.connection_message.setStyleSheet(
                f"color: {COLORS['green']}; font-weight: bold;"
            )
        else:
            self.connection_message.setText(
                f"CONNECTION INCOMPLETE — COMMAND EXIT CODE {command_exit_code}"
            )
            self.connection_message.setStyleSheet(
                f"color: {COLORS['red']}; font-weight: bold;"
            )
        self.can_process = None

    def on_can_process_error(self, error):
        self.connect_button.setEnabled(True)
        self.connect_button.setText("CONNECT BOTH CAN INTERFACES")
        self.connection_message.setText(f"TERMINAL PROCESS ERROR: {error}")
        self.connection_message.setStyleSheet(f"color: {COLORS['red']};")
        self.can_process = None

    def shutdown_all(self):
        """Stop every child application/terminal launched from this page."""
        can_pid = (
            int(self.can_process.processId())
            if self.can_process is not None
            and self.can_process.state() != QProcess.ProcessState.NotRunning else None
        )
        if can_pid and can_pid > 1:
            stop_terminal_process_group(can_pid, graceful_seconds=2.0)
        if self.can_process is not None and self.can_process.state() != QProcess.ProcessState.NotRunning:
            self.can_process.waitForFinished(4000)
            if self.can_process.state() != QProcess.ProcessState.NotRunning:
                self.can_process.kill()
                self.can_process.waitForFinished(1500)

        for process in (self.motor_process, self.motor_manager_process):
            if process is None or process.state() == QProcess.ProcessState.NotRunning:
                continue
            pgid = int(process.processId())
            if pgid > 1:
                try:
                    os.killpg(pgid, signal.SIGINT)
                except ProcessLookupError:
                    pass
            if not process.waitForFinished(5000):
                if pgid > 1:
                    try:
                        os.killpg(pgid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                if not process.waitForFinished(1500):
                    if pgid > 1:
                        try:
                            os.killpg(pgid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                    process.waitForFinished(1000)




# ============================================================
# PAGE 02 - ROBOT CONTROL
# ============================================================

class RobotControlPage(PlaceholderPage):

    MOVEIT_DIR = Path.home() / "openarmx_ws" / "src" / "openarmx_ros2" / "openarmx_bimanual_moveit_config"

    def __init__(self):
        super().__init__(
            "ROBOT CONTROL",
            "BIMANUAL MOVEIT 2  /  SIMULATION OR REAL ROBOT"
        )

        self.sim_process = None
        self.real_process = None
        self.servo_process = None
        self.csv_process = None
        self.home_process = None
        self._active_csv_mode = None

        # The selected Python program is independent of the CSV preview table.
        # Keep the historical player as the default for backward compatibility.
        self.selected_python_path = (
            Path.home() / "openarmx_ws" / "src" / "openarmx-painting-robot"
            / "scene" / "scripts" / "openarmx_csv_servo_player.py"
        )
        self._process_groups = {}
        self._pid_files = {}
        self._stopping = set()
        self._closing = False
        # The MainWindow connects this callback to the Robot Status tab.
        # CSV preview and real execution both switch to live telemetry as soon
        # as the player process starts.
        self.on_status_requested = None
        # Explicit per-launch callback prevents status monitoring from relying
        # solely on a 100 ms QProcess-state transition poll.
        self.on_csv_started = None

        grid = QGridLayout()
        grid.setSpacing(12)

        sim_panel = HUDPanel("SIMULATION ENVIRONMENT")
        sim_description = QLabel(
            "Launch the bimanual MoveIt 2 simulation without connecting to real motors."
        )
        sim_description.setObjectName("Dim")
        sim_description.setWordWrap(True)
        sim_panel.add_widget(sim_description)

        self.sim_button = QPushButton("START SIMULATION")
        self.sim_button.setMinimumHeight(56)
        self.sim_button.setStyleSheet(
            f"color: {COLORS['cyan']}; border: 1px solid {COLORS['cyan']};"
            "font-size: 13px;"
        )
        self.sim_button.clicked.connect(self.start_simulation)
        sim_panel.add_widget(self.sim_button)
        self.sim_status = QLabel("STATUS: STANDBY")
        self.sim_status.setObjectName("Dim")
        sim_panel.add_widget(self.sim_status)
        grid.addWidget(sim_panel, 0, 0)

        real_panel = HUDPanel("REAL ROBOT ENVIRONMENT")
        real_description = QLabel(
            "Launch bimanual MoveIt 2 with the CAN 2.0 hardware interface."
        )
        real_description.setObjectName("Dim")
        real_description.setWordWrap(True)
        real_panel.add_widget(real_description)

        self.real_button = QPushButton("START REAL ROBOT")
        self.real_button.setMinimumHeight(56)
        self.real_button.setStyleSheet(
            f"color: {COLORS['orange']}; border: 1px solid {COLORS['orange']};"
            "font-size: 13px;"
        )
        self.real_button.clicked.connect(self.start_real_robot)
        real_panel.add_widget(self.real_button)
        self.real_status = QLabel("STATUS: STANDBY")
        self.real_status.setObjectName("Dim")
        real_panel.add_widget(self.real_status)
        grid.addWidget(real_panel, 0, 1)

        servo_panel = HUDPanel("LEFT ARM SERVO")
        servo_description = QLabel(
            "Launch the left-arm MoveIt Servo interface using left_servo.launch.py."
        )
        servo_description.setObjectName("Dim")
        servo_description.setWordWrap(True)
        servo_panel.add_widget(servo_description)

        self.servo_button = QPushButton("START LEFT SERVO")
        self.servo_button.setMinimumHeight(56)
        self.servo_button.setStyleSheet(
            f"color: {COLORS['green']}; border: 1px solid {COLORS['green']};"
            "font-size: 13px;"
        )
        self.servo_button.clicked.connect(self.start_left_servo)
        servo_panel.add_widget(self.servo_button)
        self.servo_status = QLabel("STATUS: STANDBY")
        self.servo_status.setObjectName("Dim")
        servo_panel.add_widget(self.servo_status)
        grid.addWidget(servo_panel, 0, 2)

        csv_panel = HUDPanel("CSV SERVO PLAYER")
        csv_description = QLabel(
            "Run openarmx_csv_servo_player.py in preview mode or send its trajectory to the real robot."
        )
        csv_description.setObjectName("Dim")
        csv_description.setWordWrap(True)
        csv_panel.add_widget(csv_description)

        # Select any Python script to launch from this panel.
        python_file_row = QHBoxLayout()
        python_file_row.setSpacing(8)

        self.python_file_label = QLabel(str(self.selected_python_path))
        self.python_file_label.setObjectName("Dim")
        self.python_file_label.setWordWrap(True)

        self.python_file_button = QPushButton("SELECT PYTHON FILE")
        self.python_file_button.clicked.connect(self.browse_python_file)

        python_file_row.addWidget(self.python_file_label, 1)
        python_file_row.addWidget(self.python_file_button)
        csv_panel.add_layout(python_file_row)

        csv_buttons = QHBoxLayout()
        csv_buttons.setSpacing(10)

        self.csv_dry_button = QPushButton("RUN SELECTED FILE")
        self.csv_dry_button.setMinimumHeight(48)
        self.csv_dry_button.setStyleSheet(
            f"color: {COLORS['cyan']}; border: 1px solid {COLORS['cyan']};"
            "font-size: 12px; font-weight: bold;"
        )
        self.csv_dry_button.clicked.connect(self.start_csv_dry_run)
        csv_buttons.addWidget(self.csv_dry_button, 1)

        # Return the left arm to its configured home pose. This is a real
        # motion command, so it has a separate process and confirmation.
        self.home_button = QPushButton("BACK HOME — LEFT ARM")
        self.home_button.setMinimumHeight(48)
        self.home_button.setStyleSheet(
            f"color: {COLORS['yellow']}; border: 1px solid {COLORS['yellow']};"
            "font-size: 12px; font-weight: bold;"
        )
        self.home_button.clicked.connect(self.start_backhome)
        csv_buttons.addWidget(self.home_button, 1)

        self.csv_execute_button = QPushButton("EXECUTE ON ROBOT")
        self.csv_execute_button.setMinimumHeight(48)
        self.csv_execute_button.setStyleSheet(
            f"color: {COLORS['red']}; border: 1px solid {COLORS['red']};"
            "font-size: 12px; font-weight: bold;"
        )
        self.csv_execute_button.clicked.connect(self.start_csv_execute)
        csv_buttons.addWidget(self.csv_execute_button, 1)

        self.csv_stop_button = QPushButton("STOP & HOLD")
        self.csv_stop_button.setMinimumHeight(48)
        self.csv_stop_button.setEnabled(False)
        self.csv_stop_button.setStyleSheet(
            f"color: {COLORS['red']}; border: 1px solid {COLORS['red']};"
            "font-size: 12px; font-weight: bold;"
        )
        self.csv_stop_button.clicked.connect(self.stop_csv_player)
        csv_buttons.addWidget(self.csv_stop_button, 1)

        csv_panel.add_layout(csv_buttons)
        self.csv_status = QLabel("STATUS: STANDBY")
        self.csv_status.setObjectName("Dim")
        csv_panel.add_widget(self.csv_status)
        self.home_status = QLabel("BACK HOME: STANDBY")
        self.home_status.setObjectName("Dim")
        csv_panel.add_widget(self.home_status)
        grid.addWidget(csv_panel, 1, 0, 1, 3)

        self.layout().insertLayout(2, grid)

        terminal_panel = HUDPanel("PROCESS TERMINALS  /  LIVE OUTPUT")
        self.terminal_tabs = QTabWidget()
        self.sim_terminal = EmbeddedTerminal(self)
        self.robot_terminal = EmbeddedTerminal(self)
        self.csv_terminal = EmbeddedTerminal(self)
        for terminal in (self.sim_terminal, self.robot_terminal, self.csv_terminal):
            terminal.setMinimumHeight(190)
        self.terminal_tabs.addTab(self.sim_terminal, "SIMULATION")
        self.terminal_tabs.addTab(self.robot_terminal, "REAL ROBOT / SERVO")
        self.terminal_tabs.addTab(self.csv_terminal, "CSV SERVO PLAYER")
        terminal_panel.add_widget(self.terminal_tabs)
        self.layout().insertWidget(3, terminal_panel)

        # Keep launch interlocks synchronized with actual managed process state.
        self._csv_controls_locked = False
        self._control_state_timer = QTimer(self)
        self._control_state_timer.setInterval(250)
        self._control_state_timer.timeout.connect(self._refresh_csv_prerequisites)
        self._control_state_timer.start()
        self._refresh_csv_prerequisites()

        self.write_terminal("ROBOT CONTROL PAGE READY — three independent process terminals enabled.")

    def _terminal_for_mode(self, mode_name=None):
        name = str(mode_name or "").upper()
        if "CSV" in name:
            return self.csv_terminal
        if "SIMULATION" in name:
            return self.sim_terminal
        return self.robot_terminal

    def write_terminal(self, message, mode_name=None):
        if message:
            prefix = f"[{mode_name}] " if mode_name else ""
            line = f"{prefix}{message}"
            self._terminal_for_mode(mode_name).append_output(line + "\n")
            print(line, flush=True)

    def _read_process_group(self, process_attribute):
        process = getattr(self, process_attribute, None)
        if process is not None and process.state() != QProcess.ProcessState.NotRunning:
            pid = int(process.processId())
            if pid > 1:
                self._process_groups[process_attribute] = pid
                return pid
        return self._process_groups.get(process_attribute)

    def _record_process_group(self, process_attribute):
        pgid = self._read_process_group(process_attribute)
        if pgid:
            _, mode_name = self._process_info(process_attribute)
            self.write_terminal(
                f"Managed process group established and registered: {pgid}.", mode_name
            )

    def _process_info(self, process_attribute):
        mapping = {
            "sim_process": (self.sim_status, "SIMULATION"),
            "real_process": (self.real_status, "REAL ROBOT"),
            "servo_process": (self.servo_status, "LEFT SERVO"),
            "csv_process": (
                self.csv_status,
                self._active_csv_mode or "CSV SERVO PLAYER"
            ),
            "home_process": (self.home_status, "BACK HOME LEFT ARM"),
        }
        return mapping[process_attribute]

    def _process_button(self, process_attribute):
        buttons = {
            "sim_process": self.sim_button,
            "real_process": self.real_button,
            "servo_process": self.servo_button,
        }
        if process_attribute == "csv_process":
            return self.csv_stop_button
        if process_attribute == "home_process":
            return self.home_button
        return buttons[process_attribute]

    def _launch_moveit(
        self, script_name, process_attribute, status_label, mode_name,
        launch_command=None, working_directory=None
    ):
        launch_dir = Path(working_directory).expanduser() if working_directory else self.MOVEIT_DIR
        script_path = None

        # A ROS 2 launch command is executed directly; it does not have a
        # shell-script path to validate. Only the two MoveIt wrapper launches
        # use script_name and require a real .sh file.
        if launch_command is not None:
            if not launch_dir.is_dir():
                QMessageBox.critical(
                    self, "Launch Directory Not Found",
                    f"Cannot find directory:\n{launch_dir}"
                )
                status_label.setText("STATUS: DIRECTORY NOT FOUND")
                return
            command_body = launch_command
        else:
            if not script_name:
                QMessageBox.critical(
                    self, "Launch Configuration Error",
                    "Neither a ROS 2 launch command nor a shell script was provided."
                )
                status_label.setText("STATUS: INVALID LAUNCH CONFIGURATION")
                return
            if not self.MOVEIT_DIR.is_dir():
                QMessageBox.critical(
                    self, "MoveIt Directory Not Found",
                    f"Cannot find directory:\n{self.MOVEIT_DIR}"
                )
                status_label.setText("STATUS: DIRECTORY NOT FOUND")
                return
            script_path = self.MOVEIT_DIR / script_name
            if not script_path.is_file():
                QMessageBox.critical(
                    self, "Launch Script Not Found",
                    f"Cannot find launch script:\n{script_path}"
                )
                status_label.setText("STATUS: SCRIPT NOT FOUND")
                return
            launch_dir = self.MOVEIT_DIR
            command_body = f"bash {script_path}"

        process = getattr(self, process_attribute)
        if process is not None and process.state() != QProcess.ProcessState.NotRunning:
            self._stop_moveit(process_attribute)
            return
        if process_attribute in self._stopping:
            self.write_terminal(f"[{mode_name}] Previous session is still shutting down; wait before restarting.")
            return

        command = (
            "source /opt/ros/humble/setup.bash && "
            "source ~/openarmx_ws/install/setup.bash && "
            "unset GTK_PATH && "
            f"exec {command_body}"
        )

        self._process_groups.pop(process_attribute, None)
        self._pid_files.pop(process_attribute, None)

        process = start_embedded_command(
            self, command, launch_dir, self._terminal_for_mode(mode_name), mode_name
        )
        process.started.connect(
            lambda attr=process_attribute: self._record_process_group(attr)
        )
        process.finished.connect(
            lambda exit_code, exit_status, attr=process_attribute:
                self._process_finished(attr, exit_code, exit_status)
        )
        process.errorOccurred.connect(
            lambda error, attr=process_attribute:
                self._process_error(attr, error)
        )

        setattr(self, process_attribute, process)
        self.write_terminal(f"Started {mode_name} inside the integrated terminal.")
        process.start("setsid", ["bash", "-lc", command])
        self._set_launch_button_state(process_attribute, True)
        self._refresh_csv_prerequisites()
        if process_attribute == "csv_process":
            self._set_csv_controls_locked(True)
            if callable(self.on_status_requested):
                try:
                    self.on_status_requested()
                except Exception as exc:
                    self.write_terminal(
                        f"Could not open Robot Status automatically: {exc}",
                        mode_name
                    )
            if callable(self.on_csv_started):
                try:
                    self.on_csv_started()
                except Exception as exc:
                    self.write_terminal(
                        f"Could not reset Robot Status for the new CSV session: {exc}",
                        mode_name
                    )
        status_label.setText("STATUS: OPENING TERMINAL...")

    @staticmethod
    def _process_is_active(process):
        return (
            process is not None
            and process.state() != QProcess.ProcessState.NotRunning
        )

    def _refresh_csv_prerequisites(self):
        """Apply launch interlocks from live process state."""
        csv_active = (
            self._process_is_active(self.csv_process)
            or "csv_process" in self._stopping
            or self._csv_controls_locked
        )
        if csv_active:
            # During a CSV run, STOP & HOLD is the only enabled command.
            for button in (
                self.sim_button, self.real_button, self.servo_button,
                self.home_button, self.csv_dry_button, self.csv_execute_button
            ):
                button.setEnabled(False)
            self.csv_stop_button.setEnabled(True)
            self.csv_stop_button.setText(
                "RETRY STOP" if "csv_process" in self._stopping else "STOP & HOLD"
            )
            return

        sim_ready = (
            self._process_is_active(self.sim_process)
            and "sim_process" not in self._stopping
        )
        real_ready = (
            self._process_is_active(self.real_process)
            and "real_process" not in self._stopping
        )
        servo_ready = (
            self._process_is_active(self.servo_process)
            and "servo_process" not in self._stopping
        )
        home_active = (
            self._process_is_active(self.home_process)
            or "home_process" in self._stopping
        )

        self.sim_button.setEnabled("sim_process" not in self._stopping)
        self.servo_button.setEnabled("servo_process" not in self._stopping)
        self.real_button.setEnabled("real_process" not in self._stopping)
        self.home_button.setEnabled("home_process" not in self._stopping)

        # Simulation and real robot execution use separate prerequisites.
        can_start_dry_run = (
            sim_ready and servo_ready
            and not real_ready
            and not home_active
        )
        can_execute_robot = (
            (real_ready or sim_ready)
            and servo_ready
            and not home_active
        )

        self.csv_dry_button.setEnabled(can_start_dry_run)
        self.csv_execute_button.setEnabled(can_execute_robot)
        self.csv_stop_button.setEnabled(False)
        self.csv_stop_button.setText("STOP & HOLD")

    def _set_csv_controls_locked(self, locked):
        self._csv_controls_locked = bool(locked)
        self._refresh_csv_prerequisites()

    def _set_launch_button_state(self, process_attribute, running):
        if process_attribute == "sim_process":
            self.sim_button.setText("STOP SIMULATION" if running else "START SIMULATION")
        elif process_attribute == "real_process":
            self.real_button.setText("STOP REAL ROBOT" if running else "START REAL ROBOT")
        elif process_attribute == "servo_process":
            self.servo_button.setText("STOP LEFT SERVO" if running else "START LEFT SERVO")
        elif process_attribute == "home_process":
            self.home_button.setText("STOP BACK HOME" if running else "BACK HOME — LEFT ARM")
        elif process_attribute == "csv_process":
            if running:
                self._set_csv_controls_locked(True)
            else:
                self.csv_dry_button.setText("START DRY RUN")
                self.csv_execute_button.setText("EXECUTE ON ROBOT")
                self._set_csv_controls_locked(False)
        self._refresh_csv_prerequisites()

    def _signal_process_group(self, pgid, sig, mode_name):
        # Never allow killpg(0, ...) or killpg(1, ...): those are not a
        # dedicated child process group and could affect unrelated processes.
        if pgid is None or int(pgid) <= 1:
            self.write_terminal(
                f"[{mode_name}] Process-group signal deferred: no valid child PGID yet."
            )
            return False
        try:
            os.killpg(pgid, sig)
            self.write_terminal(f"[{mode_name}] Sent {sig.name} to process group {pgid}.")
            return True
        except ProcessLookupError:
            self.write_terminal(f"[{mode_name}] Process group {pgid} is fully terminated.")
            return False
        except PermissionError as exc:
            self.write_terminal(f"[{mode_name}] Permission error signalling process group {pgid}: {exc}")
            return False
        except OSError as exc:
            self.write_terminal(f"[{mode_name}] Process-group signal error: {exc}")
            return False

    def _stop_moveit(self, process_attribute):
        status_label, mode_name = self._process_info(process_attribute)
        process = getattr(self, process_attribute)
        pgid = self._read_process_group(process_attribute)

        if (process is None or process.state() == QProcess.ProcessState.NotRunning) and not pgid:
            self._set_launch_button_state(process_attribute, False)
            status_label.setText("STATUS: NOT RUNNING")
            return
        if process_attribute in self._stopping:
            return

        self._stopping.add(process_attribute)
        self._set_launch_button_state(process_attribute, True)
        button = self._process_button(process_attribute)
        button.setText("STOPPING...")
        button.setEnabled(False)
        status_label.setText("STATUS: REQUESTING ROS 2 SHUTDOWN...")

        if not pgid:
            wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(process_attribute))
            if wrapper_pid:
                self.write_terminal(
                    f"Command PGID is not ready; stopping managed launcher {wrapper_pid} to exit.", mode_name
                )
                try:
                    os.kill(wrapper_pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                QTimer.singleShot(
                    500, lambda attr=process_attribute: self._wait_for_process_group_and_stop(attr, 0)
                )
                return
            self.write_terminal("Waiting for the managed process to publish its process-group ID.", mode_name)
            QTimer.singleShot(
                100, lambda attr=process_attribute: self._wait_for_process_group_and_stop(attr, 0)
            )
            return

        self._begin_process_group_stop(process_attribute, pgid)

    def _wait_for_process_group_and_stop(self, process_attribute, attempt):
        status_label, mode_name = self._process_info(process_attribute)
        pgid = self._read_process_group(process_attribute)
        if pgid:
            self._begin_process_group_stop(process_attribute, pgid)
            return

        process = getattr(self, process_attribute)
        if process is None or process.state() == QProcess.ProcessState.NotRunning:
            self._finalize_shutdown(process_attribute, None)
            return
        wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(process_attribute))
        if wrapper_pid:
            try:
                os.kill(wrapper_pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        if attempt < 80:
            QTimer.singleShot(
                100, lambda attr=process_attribute, count=attempt + 1:
                    self._wait_for_process_group_and_stop(attr, count)
            )
            return

        self._stopping.discard(process_attribute)
        self._set_launch_button_state(process_attribute, True)
        button = self._process_button(process_attribute)
        button.setText("RETRY STOP")
        button.setEnabled(True)
        status_label.setText("STATUS: PROCESS ID NOT AVAILABLE — RETRY STOP")

    def _begin_process_group_stop(self, process_attribute, pgid):
        status_label, mode_name = self._process_info(process_attribute)
        self.write_terminal(f"Sending graceful SIGINT to process group {pgid}.", mode_name)
        self._signal_process_group(pgid, signal.SIGINT, mode_name)

        # CSV STOP & HOLD gives the player time to cancel its MoveIt goal and
        # send zero Servo velocity before any escalation is considered.
        if process_attribute == "csv_process":
            status_label.setText("STATUS: STOP & HOLD — WAITING FOR MOVEIT / SERVO")
            QTimer.singleShot(
                15000,
                lambda attr=process_attribute, group=pgid:
                    self._csv_stop_timeout(attr, group)
            )
            return

        status_label.setText("STATUS: GRACEFUL SHUTDOWN REQUESTED")
        QTimer.singleShot(
            8000,
            lambda attr=process_attribute, group=pgid:
                self._escalate_shutdown(attr, group, signal.SIGTERM, 3000)
        )

    def _csv_stop_timeout(self, process_attribute, pgid):
        process = getattr(self, process_attribute)
        if process is None or process.state() == QProcess.ProcessState.NotRunning:
            return
        status_label, mode_name = self._process_info(process_attribute)
        self.write_terminal(
            f"[{mode_name}] WARNING: controlled stop is taking longer than 15 seconds. "
            "No force-kill was sent; verify the robot/controller state before taking further action."
        )
        status_label.setText("STATUS: STOP REQUEST PENDING — VERIFY ROBOT")
        # Keep STOP & HOLD available for a repeated SIGINT request.
        self.csv_stop_button.setText("RETRY STOP")
        self.csv_stop_button.setEnabled(True)

    def _escalate_shutdown(self, process_attribute, pgid, sig, next_delay):
        if self._closing:
            return
        status_label, mode_name = self._process_info(process_attribute)
        if sig == signal.SIGTERM:
            self.write_terminal(f"[{mode_name}] ROS graceful shutdown timeout; escalating to SIGTERM.")
        else:
            self.write_terminal(f"[{mode_name}] Remaining processes did not exit; escalating to SIGKILL.")

        alive = self._signal_process_group(pgid, sig, mode_name)
        if sig == signal.SIGTERM:
            QTimer.singleShot(
                next_delay,
                lambda attr=process_attribute, group=pgid:
                    self._escalate_shutdown(attr, group, signal.SIGKILL, 0)
            )
        else:
            self._finalize_shutdown(process_attribute, pgid)

    def _finalize_shutdown(self, process_attribute, pgid):
        if self._closing:
            return
        status_label, mode_name = self._process_info(process_attribute)
        # One final group check/signal prevents orphaned ROS nodes remaining
        # after the original ros2 launch process has already exited.
        if pgid is not None and int(pgid) > 1:
            try:
                os.killpg(pgid, 0)
                self.write_terminal(f"[{mode_name}] Process group still exists after shutdown; final SIGKILL.")
                self._signal_process_group(pgid, signal.SIGKILL, mode_name)
            except ProcessLookupError:
                self.write_terminal(f"[{mode_name}] Confirmed: no processes remain in group {pgid}.")
        else:
            self.write_terminal(f"[{mode_name}] No valid process group remained to clean up.")

        wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(process_attribute))
        if wrapper_pid:
            try:
                os.kill(wrapper_pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

        process = getattr(self, process_attribute)
        if process is not None and process.state() != QProcess.ProcessState.NotRunning:
            # This QProcess owns the managed command; wait for it after group cleanup.
            process.waitForFinished(6000)
            if process.state() != QProcess.ProcessState.NotRunning:
                process.terminate()
                process.waitForFinished(1500)

        pid_path = self._pid_files.get(process_attribute)
        if pid_path:
            Path(pid_path).unlink(missing_ok=True)
        self._process_groups.pop(process_attribute, None)
        self._stopping.discard(process_attribute)
        self._set_launch_button_state(process_attribute, False)
        if process_attribute == "csv_process":
            self._active_csv_mode = None
            self._set_csv_controls_locked(False)
        button = self._process_button(process_attribute)
        button.setEnabled(process_attribute != "csv_process")
        status_label.setText("STATUS: STOPPED — PROCESS GROUP CLEANED")
        self.write_terminal(f"[{mode_name}] Shutdown sequence complete.")

    def _process_finished(self, process_attribute, exit_code, exit_status):
        status_label, mode_name = self._process_info(process_attribute)
        pgid = self._read_process_group(process_attribute) or self._process_groups.get(process_attribute)

        if self._closing:
            # shutdown_all() owns final process-group verification and cleanup.
            # Keep the cached PGID even if the terminal client exits first.
            return

        self.write_terminal(
            f"Managed command finished: exit_code={exit_code}, status={exit_status}.",
            mode_name
        )

        if process_attribute in self._stopping:
            status_label.setText("STATUS: VERIFYING PROCESS GROUP EXIT...")
            QTimer.singleShot(
                300,
                lambda attr=process_attribute, group=pgid:
                    self._finalize_shutdown(attr, group)
            )
            return

        if pgid:
            self._stopping.add(process_attribute)
            button = self._process_button(process_attribute)
            button.setText("CLEANING...")
            button.setEnabled(False)
            status_label.setText("STATUS: CHECKING REMAINING ROS PROCESSES...")
            QTimer.singleShot(
                300,
                lambda attr=process_attribute, group=pgid:
                    self._cleanup_after_natural_exit(attr, group)
            )
        else:
            self._set_launch_button_state(process_attribute, False)
            if process_attribute == "csv_process":
                self._active_csv_mode = None
                self._set_csv_controls_locked(False)
            self._refresh_csv_prerequisites()
            status_label.setText(f"STATUS: EXITED (CODE {exit_code})")

    def _cleanup_after_natural_exit(self, process_attribute, pgid):
        if self._closing:
            return
        status_label, mode_name = self._process_info(process_attribute)
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            self._finalize_shutdown(process_attribute, pgid)
            return
        self.write_terminal(f"[{mode_name}] Launcher exited but child processes remain; terminating the group.")
        self._signal_process_group(pgid, signal.SIGTERM, mode_name)
        QTimer.singleShot(
            2000,
            lambda attr=process_attribute, group=pgid:
                self._finalize_shutdown(attr, group)
        )

    def _process_error(self, process_attribute, error):
        status_label, mode_name = self._process_info(process_attribute)
        self.write_terminal(f"EXTERNAL TERMINAL PROCESS ERROR: {error}.", mode_name)
        pgid = self._read_process_group(process_attribute)
        if pgid:
            self._stopping.add(process_attribute)
            self._signal_process_group(pgid, signal.SIGTERM, mode_name)
            QTimer.singleShot(
                1500,
                lambda attr=process_attribute, group=pgid:
                    self._finalize_shutdown(attr, group)
            )
        else:
            self._set_launch_button_state(process_attribute, False)
            status_label.setText("STATUS: PROCESS LAUNCH ERROR")

    def shutdown_all(self, graceful_timeout=15.0):
        """
        Stop all ROS jobs started by this page. SIGINT is sent first; TERM/KILL are final fallbacks.
        """
        self._closing = True
        attributes = (
            "csv_process", "home_process", "servo_process",
            "real_process", "sim_process"
        )

        # Give just-started commands a short opportunity to publish their process ID.
        pid_deadline = time.monotonic() + 2.0
        while time.monotonic() < pid_deadline:
            QApplication.processEvents()
            for attr in attributes:
                process = getattr(self, attr)
                if process is not None and process.state() != QProcess.ProcessState.NotRunning:
                    self._read_process_group(attr)
            if all(
                getattr(self, attr) is None
                or getattr(self, attr).state() == QProcess.ProcessState.NotRunning
                or self._read_process_group(attr) is not None
                for attr in attributes
            ):
                break
            time.sleep(0.05)

        # Request graceful shutdown for every active command group in parallel.
        for attr in attributes:
            process = getattr(self, attr)
            pgid = self._read_process_group(attr) or self._process_groups.get(attr)
            active = process is not None and process.state() != QProcess.ProcessState.NotRunning
            if pgid and (active or terminal_process_group_exists(pgid)):
                _, mode_name = self._process_info(attr)
                self._signal_process_group(pgid, signal.SIGINT, mode_name)
            elif active:
                wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(attr))
                if wrapper_pid:
                    try:
                        os.kill(wrapper_pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass

        def pending_jobs():
            pending = []
            for attr in attributes:
                process = getattr(self, attr)
                pgid = self._read_process_group(attr) or self._process_groups.get(attr)
                wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(attr))
                terminal_running = (
                    process is not None
                    and process.state() != QProcess.ProcessState.NotRunning
                )
                if terminal_running or terminal_process_group_exists(pgid) or (
                    wrapper_pid is not None
                ):
                    pending.append((attr, pgid))
            return pending

        deadline = time.monotonic() + graceful_timeout
        while time.monotonic() < deadline:
            QApplication.processEvents()
            if not pending_jobs():
                break
            time.sleep(0.05)

        remaining = pending_jobs()
        for attr, pgid in remaining:
            _, mode_name = self._process_info(attr)
            if pgid:
                self._signal_process_group(pgid, signal.SIGTERM, mode_name)
            else:
                wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(attr))
                if wrapper_pid:
                    try:
                        os.kill(wrapper_pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass

        term_deadline = time.monotonic() + 2.0
        while time.monotonic() < term_deadline:
            QApplication.processEvents()
            if not pending_jobs():
                break
            time.sleep(0.05)

        remaining = pending_jobs()
        for attr, pgid in remaining:
            _, mode_name = self._process_info(attr)
            if pgid:
                self._signal_process_group(pgid, signal.SIGKILL, mode_name)
            else:
                wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(attr))
                if wrapper_pid:
                    try:
                        os.kill(wrapper_pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass

        # Wait for managed command processes after their process groups were stopped.
        for attr in attributes:
            process = getattr(self, attr)
            if process is not None and process.state() != QProcess.ProcessState.NotRunning:
                process.waitForFinished(2500)
                if process.state() != QProcess.ProcessState.NotRunning:
                    process.kill()
                    process.waitForFinished(1000)

            pgid = self._read_process_group(attr) or self._process_groups.get(attr)
            if terminal_process_group_exists(pgid):
                _, mode_name = self._process_info(attr)
                self.write_terminal(
                    f"WARNING: process group {pgid} remains after shutdown escalation.",
                    mode_name
                )
                self._signal_process_group(pgid, signal.SIGKILL, mode_name)
                time.sleep(0.1)

            pid_path = self._pid_files.get(attr)
            if pid_path:
                Path(pid_path).unlink(missing_ok=True)
                Path(pid_path).with_name(Path(pid_path).stem + ".wrapper.pid").unlink(missing_ok=True)
            self._process_groups.pop(attr, None)
            self._stopping.discard(attr)
            self._set_launch_button_state(attr, False)

    def active_process_names(self):
        names = []
        for attr in (
            "sim_process", "real_process", "servo_process",
            "csv_process", "home_process"
        ):
            process = getattr(self, attr)
            pgid = self._read_process_group(attr) or self._process_groups.get(attr)
            wrapper_pid = read_terminal_wrapper_pid(self._pid_files.get(attr))
            if (
                (process is not None and process.state() != QProcess.ProcessState.NotRunning)
                or terminal_process_group_exists(pgid)
                or wrapper_pid is not None
            ):
                names.append(self._process_info(attr)[1])
        return names

    def start_backhome(self):
        if self.home_process is not None and self.home_process.state() != QProcess.ProcessState.NotRunning:
            self._stop_moveit("home_process")
            return
        if self.csv_process is not None and self.csv_process.state() != QProcess.ProcessState.NotRunning:
            QMessageBox.warning(
                self, "CSV Servo Player Is Running",
                "Stop the CSV Servo Player before sending the arm home."
            )
            return

        script_path = (
            Path.home() / "openarmx_ws" / "src" / "openarmx-painting-robot"
            / "scene" / "scripts" / "backhome.py"
        )
        if not script_path.is_file():
            QMessageBox.critical(
                self, "Backhome Script Not Found",
                f"Cannot find program:\n{script_path}"
            )
            self.home_status.setText("STATUS: PROGRAM NOT FOUND")
            return

        answer = QMessageBox.warning(
            self,
            "RETURN LEFT ARM TO HOME",
            "This command will move the REAL LEFT ARM using backhome.py.\n\n"
            "Command: python3 backhome.py --arm left --duration 5\n\n"
            "Make sure the robot workspace is clear and it is safe to move.\n\n"
            "Continue?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        self._launch_moveit(
            None, "home_process", self.home_status, "BACK HOME LEFT ARM",
            launch_command=f"python3 {script_path} --arm left --duration 5",
            working_directory=script_path.parent
        )

    def stop_csv_player(self):
        process = self.csv_process
        if process is None or process.state() == QProcess.ProcessState.NotRunning:
            self.csv_status.setText("STATUS: CSV PLAYER IS NOT RUNNING")
            self._set_launch_button_state("csv_process", False)
            return

        if "csv_process" in self._stopping:
            pgid = self._process_groups.get("csv_process")
            self._signal_process_group(pgid, signal.SIGINT, "CSV SERVO PLAYER")
            self.write_terminal(
                "[CSV SERVO PLAYER] Repeated STOP & HOLD signal sent."
            )
            self.csv_stop_button.setEnabled(False)
            QTimer.singleShot(
                15000,
                lambda attr="csv_process", group=pgid:
                    self._csv_stop_timeout(attr, group)
            )
            return

        self._stop_moveit("csv_process")

    def browse_python_file(self):
        """Choose the Python program launched by RUN SELECTED FILE / EXECUTE."""
        start_dir = (
            self.selected_python_path.parent
            if self.selected_python_path
            else Path.home() / "openarmx_ws" / "src"
        )
        filename, _ = QFileDialog.getOpenFileName(
            self,
            "Select Python Program",
            str(start_dir),
            "Python files (*.py);;All files (*)"
        )
        if not filename:
            return

        selected = Path(filename).expanduser().resolve()
        if not selected.is_file() or selected.suffix.lower() != ".py":
            QMessageBox.warning(
                self,
                "Invalid Python Program",
                "Please select an existing .py file."
            )
            return

        self.selected_python_path = selected
        self.python_file_label.setText(str(selected))
        self.write_terminal(
            f"Selected Python program: {selected}",
            "CSV SERVO PLAYER"
        )

    def _selected_python_program(self):
        """Return the currently selected script or display a useful error."""
        script_path = Path(self.selected_python_path).expanduser()
        if not script_path.is_file():
            QMessageBox.critical(
                self,
                "Python Program Not Found",
                f"Cannot find selected Python program:\n{script_path}"
            )
            self.csv_status.setText("STATUS: PYTHON PROGRAM NOT FOUND")
            return None
        if script_path.suffix.lower() != ".py":
            QMessageBox.critical(
                self,
                "Invalid Python Program",
                "The selected file must have a .py extension."
            )
            return None
        return script_path.resolve()

    def _launch_selected_python(self, execute_on_robot=False):
        """Launch the selected script through the existing managed process group."""
        if (
            self.csv_process is not None
            and self.csv_process.state() != QProcess.ProcessState.NotRunning
        ):
            self.stop_csv_player()
            return

        script_path = self._selected_python_program()
        if script_path is None:
            return

        # Preserve the original CSV Servo Player command-line convention.
        # Other Python files are launched exactly as selected, with no
        # unexpected arguments appended.
        arguments = []
        if (
            execute_on_robot
            and script_path.name == "openarmx_csv_servo_player.py"
        ):
            try:
                source = script_path.read_text(encoding="utf-8")
            except Exception as exc:
                QMessageBox.critical(
                    self,
                    "Cannot Verify CSV Player",
                    f"Cannot read selected player source:\n{script_path}\n\n{exc}"
                )
                return

            if (
                "cancel_goal_async()" not in source
                or "signal.signal(signal.SIGINT" not in source
            ):
                QMessageBox.critical(
                    self,
                    "CSV Player Requires STOP & HOLD Update",
                    "Real execution of the original CSV Servo Player is blocked "
                    "because its source does not contain the expected controlled "
                    "trajectory-cancellation and SIGINT handling."
                )
                self.csv_status.setText(
                    "STATUS: UPDATE CSV PLAYER FOR SAFE STOP"
                )
                return

            arguments.append("--execute")

        mode = (
            "PYTHON EXECUTE"
            if execute_on_robot
            else "PYTHON RUN"
        )

        if execute_on_robot:
            answer = QMessageBox.warning(
                self,
                "PYTHON PROGRAM EXECUTION",
                "The selected Python program will be executed.\n\n"
                f"PROGRAM:\n{script_path}\n\n"
                "If this program commands the real robot, the robot may move.\n\n"
                "STOP & HOLD sends SIGINT to the managed process group. "
                "A selected custom script must implement its own safe "
                "SIGINT / trajectory-cancellation handling; the Control "
                "Station cannot guarantee that an arbitrary script will "
                "stop the robot safely.\n\n"
                "Confirm the robot workspace is clear. Continue?",
                QMessageBox.StandardButton.Yes
                | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No
            )
            if answer != QMessageBox.StandardButton.Yes:
                return

        command = " ".join(
            [shlex.quote(sys.executable), shlex.quote(str(script_path))]
            + [shlex.quote(arg) for arg in arguments]
        )

        self._active_csv_mode = mode
        self._launch_moveit(
            None,
            "csv_process",
            self.csv_status,
            self._active_csv_mode,
            launch_command=command,
            working_directory=script_path.parent
        )

    def start_csv_dry_run(self):
        self._launch_selected_python(execute_on_robot=False)

    def start_csv_execute(self):
        self._launch_selected_python(execute_on_robot=True)

    def start_simulation(self):
        self._launch_moveit(
            "run_bimanual_moveit_sim.sh", "sim_process",
            self.sim_status, "SIMULATION"
        )

    def start_left_servo(self):
        self._launch_moveit(
            None, "servo_process", self.servo_status, "LEFT SERVO",
            launch_command="ros2 launch openarmx_bimanual_moveit_config left_servo.launch.py",
            working_directory=Path.home() / "openarmx_ws"
        )

    def start_real_robot(self):
        if self.real_process is not None and self.real_process.state() != QProcess.ProcessState.NotRunning:
            self._stop_moveit("real_process")
            return

        answer = QMessageBox.warning(
            self,
            "REAL ROBOT START",
            "This will start MoveIt 2 with the real robot CAN hardware interface.\n\n"
            "Make sure the robot area is clear and both CAN interfaces are correctly connected.\n\n"
            "Do you want to continue?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        self._launch_moveit(
            "run_bimanual_moveit_with_can2.0.sh", "real_process",
            self.real_status, "REAL ROBOT"
        )


# ============================================================
# CSV SERVO PLAYER CONFIGURATION DIALOG
# ============================================================

class PlayerConfigDialog(QDialog):
    JOINT_NAMES = [f"openarmx_left_joint{i}" for i in range(1, 8)]
    SCALAR_FIELDS = [
        ("joint_limit_margin", "Joint limit margin", 0.0, 0.2, 0.001, " rad", 6),
        ("limit_replan_attempts", "Limit replan attempts", 1, 500, 1, "", 0),
        ("position_tolerance", "Position tolerance", 0.00001, 0.5, 0.001, " m", 6),
        ("orientation_tolerance", "Orientation tolerance", 0.00001, math.pi, 0.01, " rad", 6),
        ("servo_rate", "Servo rate", 1.0, 500.0, 1.0, " Hz", 2),
        ("servo_linear_gain", "Servo linear gain", 0.0, 10.0, 0.05, "", 4),
        ("servo_angular_gain", "Servo angular gain", 0.0, 10.0, 0.05, "", 4),
        ("max_linear_speed", "Maximum linear speed", 0.0001, 1.0, 0.001, " m/s", 6),
        ("max_angular_speed", "Maximum angular speed", 0.0001, 10.0, 0.001, " rad/s", 6),
    ]

    def __init__(self, config, config_path, parent=None):
        super().__init__(parent)
        self.setWindowTitle("OPENARMX CSV SERVO PLAYER CONFIGURATION")
        self.resize(760, 760)
        self.scalar_widgets = {}
        self.limit_widgets = {}

        root = QVBoxLayout(self)
        path_label = QLabel(f"CONFIG FILE: {config_path}")
        path_label.setWordWrap(True)
        root.addWidget(path_label)

        form = QFormLayout()
        for key, label, minimum, maximum, step, suffix, decimals in self.SCALAR_FIELDS:
            if key == "limit_replan_attempts":
                widget = QSpinBox()
                widget.setRange(int(minimum), int(maximum))
                widget.setSingleStep(int(step))
            else:
                widget = QDoubleSpinBox()
                widget.setDecimals(decimals)
                widget.setRange(float(minimum), float(maximum))
                widget.setSingleStep(float(step))
                widget.setSuffix(suffix)
                widget.setKeyboardTracking(False)
            widget.setValue(config[key])
            self.scalar_widgets[key] = widget
            form.addRow(label, widget)
        root.addLayout(form)

        limits_label = QLabel("LEFT ARM JOINT LIMITS  /  RADIANS")
        limits_label.setStyleSheet("font-weight:bold; color:#42D9FF; padding-top:8px;")
        root.addWidget(limits_label)
        self.limit_table = QTableWidget(7, 3)
        self.limit_table.setHorizontalHeaderLabels(["JOINT", "PHYSICAL LOWER", "PHYSICAL UPPER"])
        self.limit_table.verticalHeader().setVisible(False)
        self.limit_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.limit_table.setMinimumHeight(250)
        for row, name in enumerate(self.JOINT_NAMES):
            self.limit_table.setItem(row, 0, QTableWidgetItem(name))
            low, high = config["joint_limits"][name]
            for col, value in ((1, low), (2, high)):
                spin = QDoubleSpinBox()
                spin.setDecimals(5)
                spin.setRange(-10.0, 10.0)
                spin.setSingleStep(0.01)
                spin.setKeyboardTracking(False)
                spin.setValue(float(value))
                self.limit_table.setCellWidget(row, col, spin)
                self.limit_widgets[(name, col)] = spin
        root.addWidget(self.limit_table, 1)

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def get_config(self):
        result = {}
        for key, widget in self.scalar_widgets.items():
            result[key] = int(widget.value()) if key == "limit_replan_attempts" else float(widget.value())
        result["joint_limits"] = {}
        for name in self.JOINT_NAMES:
            result["joint_limits"][name] = [
                float(self.limit_widgets[(name, 1)].value()),
                float(self.limit_widgets[(name, 2)].value()),
            ]
        return result


# ============================================================
# PAGE 03 - ROBOT STATUS
# ============================================================

class RobotStatusPage(QWidget):

    DEFAULT_CSV = (
        Path.home() / "openarmx_ws" / "src" / "openarmx-painting-robot"
        / "scene" / "scripts" / "final.csv"
    )
    TELEMETRY_TOPIC = "/openarmx/csv_servo_player/telemetry"
    CONFIG_PATH = (
        Path.home() / "openarmx_ws" / "src" / "openarmx-painting-robot"
        / "scene" / "scripts" / "openarmx_csv_servo_player_config.json"
    )
    FAULT_HISTORY_PATH = (
        Path.home() / ".local" / "state" / "openarmx_control_station"
        / "fault_history.jsonl"
    )
    JOINT_NAMES = [f"openarmx_left_joint{i}" for i in range(1, 8)]
    POSE_FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw")
    DEFAULT_PLAYER_CONFIG = {
        "joint_limit_margin": 0.001,
        "limit_replan_attempts": 25,
        "position_tolerance": 0.005,
        "orientation_tolerance": 0.05235987755982989,
        "servo_rate": 100,
        "servo_linear_gain": 0.8,
        "servo_angular_gain": 0.8,
        "max_linear_speed": 0.015,
        "max_angular_speed": 0.08,
        "joint_limits": {
            "openarmx_left_joint1": [-1.25, 3.0],
            "openarmx_left_joint2": [-1.7, 1.7],
            "openarmx_left_joint3": [-1.57, 1.57],
            "openarmx_left_joint4": [0.0, 1.8],
            "openarmx_left_joint5": [-1.5, 1.5],
            "openarmx_left_joint6": [-0.75, 0.75],
            "openarmx_left_joint7": [-1.4, 1.4],
        },
    }

    def __init__(self, robot_control_page=None):
        super().__init__()
        self.robot_control_page = robot_control_page
        self.csv_path = Path(os.environ.get("OPENARMX_CSV", str(self.DEFAULT_CSV))).expanduser()
        self.config_path = self.CONFIG_PATH.expanduser()
        self.player_reported_config_path = None
        self.csv_rows = []
        self.telemetry_buffer = ""
        self.last_telemetry = None
        self.player_was_running = False
        self.telemetry_session_started_at = 0.0
        self.telemetry_reader_retry_at = 0.0
        self.session_fault_recorded = False
        self.tcp_alarm_rows = set()
        self.tcp_alarm_phase = False
        self.servo_display_snapshot = None
        self.last_followed_waypoint_row = -1
        # Use a plain subprocess reader thread for ROS telemetry. The worker
        # only transfers text lines through a thread-safe queue; all Qt widget
        # updates remain on the GUI thread's QTimer.
        self.telemetry_process = None
        self.telemetry_queue = queue.Queue(maxsize=2000)
        self.telemetry_thread = None

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)
        scroll.setWidget(content)
        outer.addWidget(scroll)

        heading = QLabel("ROBOT STATUS  /  CSV SERVO LIVE MONITOR")
        heading.setObjectName("Section")
        layout.addWidget(heading)

        alert_panel = HUDPanel("ROBOT HEALTH / ACTIVE FAULTS")
        self.health_banner = QLabel("WAITING FOR ROBOT TELEMETRY")
        self.health_banner.setWordWrap(True)
        self.health_banner.setMinimumHeight(42)
        self.health_banner.setAlignment(Qt.AlignmentFlag.AlignVCenter)
        self.health_details = QPlainTextEdit()
        self.health_details.setReadOnly(True)
        self.health_details.setMaximumHeight(220)
        self.health_details.setPlaceholderText("No diagnostic information received yet.")
        alert_panel.add_widget(self.health_banner)
        alert_panel.add_widget(self.health_details)
        layout.addWidget(alert_panel)
        self._set_health_state("UNKNOWN", [
            "Robot telemetry has not arrived yet. Start the CSV player to enable live diagnostics."
        ])

        top = QHBoxLayout()
        self.telemetry_status = QLabel("PLAYER TELEMETRY: WAITING")
        self.telemetry_status.setObjectName("Value")
        top.addWidget(self.telemetry_status, 1)
        self.stage_label = QLabel("STAGE: --")
        self.stage_label.setObjectName("Dim")
        top.addWidget(self.stage_label)
        self.config_button = QPushButton("EDIT PLAYER CONFIG")
        self.config_button.clicked.connect(self.edit_player_config)
        top.addWidget(self.config_button)
        layout.addLayout(top)

        progress_panel = HUDPanel("CSV PLAYBACK PROGRESS")
        progress_row = QHBoxLayout()
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 1000)
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat("%p%")
        progress_row.addWidget(self.progress_bar, 1)
        self.progress_label = QLabel("0 / 0 WAYPOINTS")
        self.progress_label.setMinimumWidth(150)
        progress_row.addWidget(self.progress_label)
        progress_panel.add_layout(progress_row)
        self.current_point_label = QLabel("GROUP --  /  WAYPOINT --  /  CSV LINE --")
        self.current_point_label.setObjectName("Dim")
        progress_panel.add_widget(self.current_point_label)
        layout.addWidget(progress_panel)

        config_panel = HUDPanel("CSV SERVO PLAYER CONFIGURATION")
        self.config_path_label = QLabel(f"CONFIG FILE: {self.config_path}")
        self.config_path_label.setObjectName("Dim")
        self.config_path_label.setWordWrap(True)
        config_panel.add_widget(self.config_path_label)
        self.config_summary = QLabel("CONFIGURATION: WAITING FOR PLAYER TELEMETRY")
        self.config_summary.setWordWrap(True)
        self.config_summary.setObjectName("Value")
        config_panel.add_widget(self.config_summary)
        self.player_config_summary = QLabel("PLAYER RUNTIME CONFIG: WAITING FOR TELEMETRY")
        self.player_config_summary.setWordWrap(True)
        self.player_config_summary.setObjectName("Dim")
        config_panel.add_widget(self.player_config_summary)
        layout.addWidget(config_panel)

        live_grid = QGridLayout()
        live_grid.setSpacing(10)

        joint_panel = HUDPanel(
            "LEFT ARM JOINT FEEDBACK / RAD  |  SAFE RANGE INCLUDES CONFIGURED MARGIN"
        )
        self.joint_table = QTableWidget(7, 6)
        self.joint_table.setHorizontalHeaderLabels(
            ["JOINT", "PLAN", "ACTUAL", "ERROR", "SAFE RANGE", "PHYSICAL RANGE"]
        )
        self._configure_table(self.joint_table)
        self.joint_table.setMinimumHeight(300)
        self.joint_table.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.joint_table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.joint_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch
        )
        self.joint_alarm_rows = set()
        self.joint_alarm_phase = False
        self.joint_row_severity = {}
        self.joint_limit_excess = {}
        self.joint_feedback_source_label = QLabel(
            "FEEDBACK SOURCE: /joint_states  |  WAITING FOR FRESH ROS JOINTSTATE"
        )
        self.joint_feedback_source_label.setObjectName("Dim")
        self.joint_feedback_source_label.setWordWrap(True)
        for row, name in enumerate(self.JOINT_NAMES):
            self.joint_table.setItem(row, 0, QTableWidgetItem(name.replace("openarmx_left_joint", "J")))
            for col in range(1, 6):
                self.joint_table.setItem(row, col, QTableWidgetItem("--"))
        joint_panel.add_widget(self.joint_table)
        joint_panel.add_widget(self.joint_feedback_source_label)
        live_grid.addWidget(joint_panel, 0, 0)

        tcp_panel = HUDPanel("WAYPOINT -- / --")
        self.tcp_panel = tcp_panel
        self.tcp_table = QTableWidget(7, 4)
        self.tcp_table.setHorizontalHeaderLabels(["POSITION", "TARGET", "ACTUAL", "ERROR"])
        self._configure_table(self.tcp_table)
        for row, field in enumerate(self.POSE_FIELDS):
            self.tcp_table.setItem(row, 0, QTableWidgetItem(field))
            for col in range(1, 4):
                self.tcp_table.setItem(row, col, QTableWidgetItem("--"))
        tcp_panel.add_widget(self.tcp_table)
        self.tcp_error_summary = QLabel("POSITION ERROR: --  |  ORIENTATION ERROR: --")
        self.tcp_error_summary.setObjectName("Dim")
        tcp_panel.add_widget(self.tcp_error_summary)
        live_grid.addWidget(tcp_panel, 0, 1)

        correction_panel = HUDPanel("LAST NONZERO SERVO TWIST PUBLISHED / COMMAND FRAME")
        self.correction_table = QTableWidget(6, 3)
        self.correction_table.setHorizontalHeaderLabels(
            ["COMMAND", "CURRENT CORRECTION", "LAST PUBLISHED"]
        )
        self._configure_table(self.correction_table)
        correction_names = [
            "Linear X (mm/s)", "Linear Y (mm/s)", "Linear Z (mm/s)",
            "Angular X (deg/s)", "Angular Y (deg/s)", "Angular Z (deg/s)"
        ]
        for row, name in enumerate(correction_names):
            self.correction_table.setItem(row, 0, QTableWidgetItem(name))
            self.correction_table.setItem(row, 1, QTableWidgetItem("--"))
            self.correction_table.setItem(row, 2, QTableWidgetItem("--"))
        correction_panel.add_widget(self.correction_table)
        self.servo_command_frame_label = QLabel("COMMAND FRAME: --")
        self.servo_command_frame_label.setObjectName("Dim")
        correction_panel.add_widget(self.servo_command_frame_label)
        servo_result_label = QLabel("POST-SERVO TCP POSE / CHANGE  |  NONZERO COMMANDS SENT: 0")
        servo_result_label.setObjectName("Dim")
        self.servo_result_label = servo_result_label
        correction_panel.add_widget(servo_result_label)
        self.servo_result_table = QTableWidget(7, 4)
        self.servo_result_table.setHorizontalHeaderLabels(
            ["POSITION", "BEFORE", "AFTER", "DELTA"]
        )
        self._configure_table(self.servo_result_table)
        for row, field in enumerate(self.POSE_FIELDS):
            self.servo_result_table.setItem(row, 0, QTableWidgetItem(field))
            for column in range(1, 4):
                self.servo_result_table.setItem(row, column, QTableWidgetItem("--"))
        correction_panel.add_widget(self.servo_result_table)
        live_grid.addWidget(correction_panel, 1, 0)

        detail_panel = HUDPanel("PLAYER / FEEDBACK DETAILS")
        self.detail_text = QPlainTextEdit()
        self.detail_text.setReadOnly(True)
        self.detail_text.setMaximumHeight(150)
        self.detail_text.setPlaceholderText("Waiting for CSV Servo Player telemetry...")
        detail_panel.add_widget(self.detail_text)
        history_row = QHBoxLayout()
        self.fault_history_button = QPushButton("VIEW PERSISTENT ERROR HISTORY")
        self.fault_history_button.clicked.connect(self.show_fault_history)
        history_row.addWidget(self.fault_history_button)
        self.fault_history_count = QLabel("SAVED FAULTS: 0")
        self.fault_history_count.setObjectName("Dim")
        try:
            saved_count = (
                len(self.FAULT_HISTORY_PATH.read_text(encoding="utf-8").splitlines())
                if self.FAULT_HISTORY_PATH.is_file() else 0
            )
            self.fault_history_count.setText(f"SAVED FAULTS: {saved_count}")
        except OSError:
            self.fault_history_count.setText("SAVED FAULTS: UNAVAILABLE")
        history_row.addWidget(self.fault_history_count, 1)
        detail_panel.add_layout(history_row)
        live_grid.addWidget(detail_panel, 1, 1)

        layout.addLayout(live_grid)

        csv_panel = HUDPanel("CSV WAYPOINT LIST  /  CURRENT WAYPOINT AUTO-FOLLOW")
        file_row = QHBoxLayout()
        self.csv_path_label = QLabel(str(self.csv_path))
        self.csv_path_label.setObjectName("Dim")
        self.csv_path_label.setWordWrap(True)
        file_row.addWidget(self.csv_path_label, 1)
        self.browse_csv_button = QPushButton("BROWSE CSV")
        self.browse_csv_button.clicked.connect(self.browse_csv)
        file_row.addWidget(self.browse_csv_button)
        self.load_csv_button = QPushButton("LOAD CSV")
        self.load_csv_button.clicked.connect(self.load_csv_table)
        file_row.addWidget(self.load_csv_button)
        csv_panel.add_layout(file_row)

        self.waypoint_table = QTableWidget(0, 10)
        self.waypoint_table.setHorizontalHeaderLabels(
            ["#", "GROUP", "t", "x", "y", "z", "qx", "qy", "qz", "qw"]
        )
        self._configure_table(self.waypoint_table)
        self.waypoint_table.setMinimumHeight(340)
        self.waypoint_table.setVerticalScrollMode(
            QAbstractItemView.ScrollMode.ScrollPerItem
        )
        # Keep CSV rows visually uniform; current-waypoint selection is styled separately.
        self.waypoint_table.setAlternatingRowColors(False)
        csv_panel.add_widget(self.waypoint_table)
        self.csv_summary = QLabel("CSV NOT LOADED")
        self.csv_summary.setObjectName("Dim")
        csv_panel.add_widget(self.csv_summary)
        layout.addWidget(csv_panel, 1)

        # High-contrast theme scoped to ROBOT STATUS only.
        # Keep every panel near-black and use bright foreground colors so
        # live values, table headers, and small status labels remain readable.
        self.setStyleSheet("""
            QWidget {
                background-color: #050607;
                color: #F4F7FA;
                font-size: 11px;
            }
            QFrame#Panel {
                background-color: #080B0E;
                color: #F4F7FA;
                border: 1px solid #35424D;
                border-radius: 5px;
            }
            QFrame#SubPanel {
                background-color: #0D1116;
                color: #F4F7FA;
                border: 1px solid #35424D;
            }
            QLabel {
                color: #F4F7FA;
                background: transparent;
            }
            QLabel#Section {
                color: #42D9FF;
                font-size: 12px;
                font-weight: bold;
            }
            QLabel#Dim {
                color: #C2CDD6;
                font-size: 11px;
            }
            QLabel#Value {
                color: #55F2A5;
                font-size: 17px;
                font-weight: bold;
            }
            QTableWidget {
                background-color: #080B0E;
                alternate-background-color: #11171D;
                color: #F4F7FA;
                gridline-color: #394651;
                border: 1px solid #46535E;
                selection-background-color: #174B68;
                selection-color: #FFFFFF;
                font-size: 11px;
            }
            QTableWidget::item {
                color: #F4F7FA;
                padding: 5px;
            }
            QTableWidget::item:alternate {
                background-color: #11171D;
            }
            QHeaderView::section {
                background-color: #18212A;
                color: #FFFFFF;
                border: 1px solid #46535E;
                padding: 7px 4px;
                font-size: 11px;
                font-weight: bold;
            }
            QPlainTextEdit {
                background-color: #080B0E;
                color: #EAF1F6;
                border: 1px solid #46535E;
                font-size: 10px;
                selection-background-color: #174B68;
            }
            QProgressBar {
                background-color: #151B21;
                color: #FFFFFF;
                border: 1px solid #46535E;
                border-radius: 4px;
                min-height: 20px;
                text-align: center;
                font-weight: bold;
            }
            QProgressBar::chunk {
                background-color: #00B978;
                border-radius: 3px;
            }
            QLabel#HealthCritical {
                color: #FFFFFF; background-color: #A51D2D;
                border: 2px solid #FF5968; border-radius: 5px;
                padding: 8px; font-size: 14px; font-weight: bold;
            }
            QLabel#HealthWarning {
                color: #171006; background-color: #F2A900;
                border: 2px solid #FFD166; border-radius: 5px;
                padding: 8px; font-size: 14px; font-weight: bold;
            }
            QLabel#HealthOK {
                color: #071A12; background-color: #55F2A5;
                border: 2px solid #00B978; border-radius: 5px;
                padding: 8px; font-size: 14px; font-weight: bold;
            }
            QLabel#HealthUnknown {
                color: #FFFFFF; background-color: #46535E;
                border: 2px solid #82909B; border-radius: 5px;
                padding: 8px; font-size: 14px; font-weight: bold;
            }
            QPushButton {
                background-color: #151D25;
                color: #F4F7FA;
                border: 1px solid #52616D;
                padding: 8px 12px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #20303D;
                color: #FFFFFF;
                border: 1px solid #42D9FF;
            }
        """)

        self.load_csv_table()
        try:
            self._update_config_display(self._read_player_config())
        except Exception as exc:
            self.config_summary.setText(f"CONFIGURATION ERROR: {exc}")
        self.monitor_timer = QTimer(self)
        self.monitor_timer.timeout.connect(self._monitor_player)
        self.monitor_timer.start(100)
        # Keep one ROS topic subscriber alive across player exits/restarts.
        # This prevents a fast-failing player from exiting before a new
        # ros2 topic echo process has discovered the publisher.
        self._start_telemetry_reader()

        # Blink the single worst joint-limit violation (actual feedback,
        # planned endpoint, or full planned trajectory envelope). Telemetry
        # selects the offending row; this timer only alternates its visual warning.
        self.joint_alarm_timer = QTimer(self)
        self.joint_alarm_timer.timeout.connect(self._blink_joint_limit_rows)
        self.joint_alarm_timer.start(450)

    @classmethod
    def _validate_player_config(cls, config):
        required = set(cls.DEFAULT_PLAYER_CONFIG)
        if not isinstance(config, dict) or set(config) != required:
            raise ValueError("Configuration keys do not match the CSV Servo Player schema.")
        normalized = dict(config)
        positive = (
            "position_tolerance", "orientation_tolerance", "servo_rate",
            "max_linear_speed", "max_angular_speed"
        )
        nonnegative = ("joint_limit_margin", "servo_linear_gain", "servo_angular_gain")
        for key in positive + nonnegative:
            value = float(config[key])
            if not math.isfinite(value) or (value <= 0.0 if key in positive else value < 0.0):
                raise ValueError(f"{key} has an invalid value: {value}")
            normalized[key] = value
        attempts = int(config["limit_replan_attempts"])
        if attempts < 1 or attempts > 500:
            raise ValueError("limit_replan_attempts must be between 1 and 500")
        normalized["limit_replan_attempts"] = attempts
        limits = config["joint_limits"]
        if not isinstance(limits, dict) or set(limits) != set(cls.JOINT_NAMES):
            raise ValueError("joint_limits must define left arm joints 1 through 7.")
        margin = normalized["joint_limit_margin"]
        clean_limits = {}
        for name in cls.JOINT_NAMES:
            bounds = limits[name]
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
                raise ValueError(f"{name} must contain [lower, upper].")
            low, high = float(bounds[0]), float(bounds[1])
            if not math.isfinite(low) or not math.isfinite(high) or low >= high:
                raise ValueError(f"{name} has invalid physical limits.")
            safe_low = low if abs(low) <= 1e-9 else low + margin
            safe_high = high - margin
            if safe_low >= safe_high:
                raise ValueError(f"Joint margin leaves no safe range for {name}.")
            clean_limits[name] = [low, high]
        normalized["joint_limits"] = clean_limits
        return normalized

    def _read_player_config(self):
        if not self.config_path.is_file():
            return json.loads(json.dumps(self.DEFAULT_PLAYER_CONFIG))
        with self.config_path.open("r", encoding="utf-8") as stream:
            return self._validate_player_config(json.load(stream))

    def _update_config_display(self, config, reported_path=None, runtime=False):
        if reported_path:
            self.player_reported_config_path = str(reported_path)
            try:
                same_path = Path(reported_path).expanduser().resolve() == self.config_path.resolve()
            except OSError:
                same_path = str(Path(reported_path).expanduser()) == str(self.config_path)
            self.config_button.setEnabled(same_path)
            self.config_button.setToolTip(
                "" if same_path else "Player is loading a different config file. Editing is disabled to avoid changing the wrong file."
            )
        else:
            self.config_button.setEnabled(True)
        path_text = f"GUI CONFIG: {self.config_path}"
        if self.player_reported_config_path:
            path_text += f"\nLAST PLAYER REPORTED: {self.player_reported_config_path}"
        self.config_path_label.setText(path_text)
        if not isinstance(config, dict):
            if runtime:
                self.player_config_summary.setText("PLAYER RUNTIME CONFIG: NOT PROVIDED BY TELEMETRY")
            return
        try:
            summary = (
                f"MARGIN {float(config['joint_limit_margin']):.4f} rad  |  "
                f"REPLAN {int(config['limit_replan_attempts'])}  |  "
                f"POSITION TOL {float(config['position_tolerance']) * 1000.0:.2f} mm  |  "
                f"ORIENTATION TOL {math.degrees(float(config['orientation_tolerance'])):.2f} deg\n"
                f"SERVO {float(config['servo_rate']):.1f} Hz  |  "
                f"LINEAR GAIN {float(config['servo_linear_gain']):.3f}  |  "
                f"ANGULAR GAIN {float(config['servo_angular_gain']):.3f}  |  "
                f"MAX LINEAR {float(config['max_linear_speed']) * 1000.0:.2f} mm/s  |  "
                f"MAX ANGULAR {math.degrees(float(config['max_angular_speed'])):.2f} deg/s"
            )
            if runtime:
                self.player_config_summary.setText("PLAYER RUNTIME: " + summary)
            else:
                self.config_summary.setText("CONFIG FILE: " + summary)
        except (KeyError, TypeError, ValueError):
            if runtime:
                self.player_config_summary.setText("PLAYER RUNTIME CONFIGURATION TELEMETRY IS INCOMPLETE")
            else:
                self.config_summary.setText("CONFIG FILE IS INCOMPLETE")

    def edit_player_config(self):
        player = self.robot_control_page.csv_process if self.robot_control_page else None
        if player is not None and player.state() != QProcess.ProcessState.NotRunning:
            QMessageBox.warning(
                self, "Stop CSV Servo Player First",
                "The player reads this JSON configuration at startup.\n\n"
                "Stop the CSV Servo Player before editing, save the settings, "
                "then start it again to apply them."
            )
            return
        try:
            config = self._read_player_config()
        except Exception as exc:
            QMessageBox.critical(self, "Invalid Player Configuration", str(exc))
            return
        dialog = PlayerConfigDialog(config, self.config_path, self)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        try:
            updated = self._validate_player_config(dialog.get_config())
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.config_path.with_name(self.config_path.name + ".tmp")
            with temporary.open("w", encoding="utf-8") as stream:
                json.dump(updated, stream, indent=4, ensure_ascii=False)
                stream.write("\n")
            os.replace(temporary, self.config_path)

            # Read the exact file back from disk. The CSV player loads this
            # adjacent JSON file at process startup, so verify persistence
            # before telling the operator the new values are ready.
            persisted = self._read_player_config()
            if persisted != updated:
                raise RuntimeError(
                    "Saved configuration does not match the values read back from disk."
                )

            self._update_config_display(persisted)
            QMessageBox.information(
                self, "Configuration Saved and Verified",
                f"Settings saved and verified successfully:\n{self.config_path}\n\n"
                "The next DRY RUN or EXECUTE ON ROBOT launch will load these exact values. "
                "The Robot Status page will display the configuration actually reported "
                "by the running CSV player."
            )
        except Exception as exc:
            QMessageBox.critical(self, "Configuration Save Failed", str(exc))

    def _blink_joint_limit_rows(self):
        if not self.joint_alarm_rows and not self.tcp_alarm_rows:
            return
        self.joint_alarm_phase = not self.joint_alarm_phase
        self.tcp_alarm_phase = self.joint_alarm_phase
        self._render_joint_alarm_rows()
        self._render_tcp_alarm_rows()

    def _render_tcp_alarm_rows(self):
        for row in range(self.tcp_table.rowCount()):
            for column in range(1, self.tcp_table.columnCount()):
                item = self.tcp_table.item(row, column)
                if item is None:
                    continue
                if row in self.tcp_alarm_rows:
                    background = QColor(210, 45, 65, 92) if self.tcp_alarm_phase else QColor(110, 35, 45, 48)
                    item.setBackground(QColor(background))
                    item.setForeground(QColor("#FFFFFF"))
                elif column == 3:
                    try:
                        value = float(item.text().split()[0])
                    except (ValueError, IndexError):
                        self._color_cell(self.tcp_table, row, column, "unknown")
                    else:
                        if abs(value) < 1e-12:
                            self._color_cell(self.tcp_table, row, column, "normal")
                        elif value > 0.0:
                            item.setBackground(QColor("#4A2D0A"))
                            item.setForeground(QColor("#FFC36B"))
                        else:
                            item.setBackground(QColor("#102E49"))
                            item.setForeground(QColor("#75D0FF"))
                else:
                    self._color_cell(self.tcp_table, row, column, "unknown")

    def _render_joint_alarm_rows(self):
        for row in range(self.joint_table.rowCount()):
            if row in self.joint_alarm_rows:
                background = QColor(210, 45, 65, 92) if self.joint_alarm_phase else QColor(110, 35, 45, 48)
                foreground = "#FFFFFF"
                for column in range(self.joint_table.columnCount()):
                    item = self.joint_table.item(row, column)
                    if item is not None:
                        item.setBackground(QColor(background))
                        item.setForeground(QColor(foreground))
            else:
                # Non-alarm rows retain their normal severity-based styling.
                severity = self.joint_row_severity.get(row, "unknown")
                for column in range(1, self.joint_table.columnCount()):
                    self._color_cell(self.joint_table, row, column, severity)

    @staticmethod
    def _color_cell(table, row, column, severity):
        item = table.item(row, column)
        if item is None:
            return
        palette = {
            "critical": ("#65151F", "#FFFFFF"),
            "warning": ("#5A410B", "#FFE3A3"),
            "normal": ("#10251D", "#BDF8D7"),
            "unknown": ("#202830", "#D5DEE6"),
        }
        background, foreground = palette.get(severity, palette["unknown"])
        item.setBackground(QColor(background))
        item.setForeground(QColor(foreground))

    def _set_health_state(self, severity, messages):
        styles = {
            "CRITICAL": ("HealthCritical", "⛔ CRITICAL — ROBOT CONDITION REQUIRES ATTENTION"),
            "WARNING": ("HealthWarning", "⚠ WARNING — CHECK ROBOT CONDITION"),
            "OK": ("HealthOK", "✓ NORMAL — NO ACTIVE FAULTS DETECTED"),
            "UNKNOWN": ("HealthUnknown", "● STATUS UNKNOWN — WAITING FOR VALID FEEDBACK"),
        }
        object_name, headline = styles.get(severity, styles["UNKNOWN"])
        self.health_banner.setObjectName(object_name)
        self.health_banner.setText(headline)
        self.health_banner.style().unpolish(self.health_banner)
        self.health_banner.style().polish(self.health_banner)
        self.health_details.setPlainText("\n".join(messages) if messages else "No active issues.")

    def _evaluate_robot_health(self, data):
        critical, warnings = [], []
        states = data.get("joint_limit_state") or {}
        fault = data.get("fault") if isinstance(data.get("fault"), dict) else None
        if fault:
            fault_type = str(fault.get("type") or "PLAYER_ERROR")
            fault_message = str(fault.get("message") or data.get("last_error") or "Unspecified player failure")
            critical.append(f"FAILURE TYPE: {fault_type}")
            critical.append(f"ROOT CAUSE: {fault_message}")
            for item in fault.get("joints") or []:
                joint = str(item.get("joint") or "UNKNOWN JOINT")
                critical.append(
                    f"{joint}: planned [{self._fmt(item.get('trajectory_min_rad'), 3)}, "
                    f"{self._fmt(item.get('trajectory_max_rad'), 3)}] rad; "
                    f"allowed [{self._fmt(item.get('allowed_lower_rad'), 3)}, "
                    f"{self._fmt(item.get('allowed_upper_rad'), 3)}] rad; "
                    f"excess low={self._fmt(item.get('lower_excess_rad'), 3)} rad, "
                    f"high={self._fmt(item.get('upper_excess_rad'), 3)} rad."
                )
            pe = data.get("position_error_m")
            oe = data.get("orientation_error_rad")
            critical.append(
                "TCP ERROR AT FAILURE: position="
                f"{self._fmt(pe * 1000.0 if pe is not None else None, 2)} mm, "
                "orientation="
                f"{self._fmt(math.degrees(oe) if oe is not None else None, 3)} deg."
            )
            actual_joints = data.get("joint_actual_rad") or {}
            critical.append(
                "MEASURED JOINTS AT FAILURE: "
                + ", ".join(
                    f"J{i + 1}={self._fmt(actual_joints.get(name), 3)} rad"
                    for i, name in enumerate(self.JOINT_NAMES)
                )
            )
        for name in self.JOINT_NAMES:
            state = states.get(name) or {}
            actual = state.get("actual_rad")
            low, high = state.get("physical_lower_rad"), state.get("physical_upper_rad")
            safe_low, safe_high = state.get("safe_lower_rad"), state.get("safe_upper_rad")
            tmin, tmax = state.get("trajectory_min_rad"), state.get("trajectory_max_rad")
            label = name.replace("openarmx_left_joint", "J")
            if actual is None:
                warnings.append(f"{label}: joint feedback missing; cannot verify its limit.")
            elif low is not None and high is not None and (actual < low - 1e-6 or actual > high + 1e-6):
                critical.append(
                    f"{label}: ACTUAL {actual:.4f} rad is outside physical limits [{low:.4f}, {high:.4f}] rad. "
                    "Stop motion and inspect the joint position and limit configuration."
                )
            elif state.get("actual_within_safe_range") is False:
                warnings.append(
                    f"{label}: actual {actual:.4f} rad is outside configured SAFE range "
                    f"[{self._fmt(safe_low, 3)}, {self._fmt(safe_high, 3)}] rad."
                )
            if (
                (tmin is not None and safe_low is not None and tmin < safe_low - 1e-6)
                or (tmax is not None and safe_high is not None and tmax > safe_high + 1e-6)
            ):
                critical.append(
                    f"{label}: planned trajectory [{self._fmt(tmin, 3)}, {self._fmt(tmax, 3)}] rad "
                    f"exceeds safe range [{self._fmt(safe_low, 3)}, {self._fmt(safe_high, 3)}] rad. "
                    "Do not execute until the trajectory or limits are corrected."
                )

        config = data.get("config") if isinstance(data.get("config"), dict) else {}
        pe, oe = data.get("position_error_m"), data.get("orientation_error_rad")
        pos_tol, ori_tol = config.get("position_tolerance"), config.get("orientation_tolerance")
        if pe is not None and pos_tol is not None and pe > float(pos_tol):
            warnings.append(
                f"TCP position tracking error {pe * 1000.0:.2f} mm exceeds configured tolerance "
                f"{float(pos_tol) * 1000.0:.2f} mm. Check servo tracking and target reachability."
            )
        if oe is not None and ori_tol is not None and oe > float(ori_tol):
            warnings.append(
                f"TCP orientation error {math.degrees(oe):.2f}° exceeds configured tolerance "
                f"{math.degrees(float(ori_tol)):.2f}°. Check orientation tracking."
            )

        stage = str(data.get("stage") or "").strip()
        stage_upper = stage.upper()
        if any(token in stage_upper for token in ("ERROR", "FAILED", "FAILURE", "EXCEPTION", "FAULT", "ABORT")):
            critical.append(
                f"Player stage reports '{stage}'. Read the CSV SERVO PLAYER terminal for the detailed exception."
            )
        servo_status = data.get("servo_status")
        if servo_status is None:
            warnings.append("MoveIt Servo status has not been received; its safety state is unverified.")
        elif int(servo_status) != 0:
            warnings.append(
                f"MoveIt Servo status code is {servo_status} (non-zero). "
                "Inspect the Servo terminal and status-code definitions before continuing."
            )

        if critical:
            self._set_health_state("CRITICAL", critical + warnings)
        elif warnings:
            self._set_health_state("WARNING", warnings)
        elif states:
            self._set_health_state("OK", [
                "All reported joint positions are within their configured safe ranges.",
                "No player failure stage or TCP tolerance violation was reported.",
                "Telemetry checks do not guarantee collision-free or hardware-safe motion."
            ])
        else:
            self._set_health_state("UNKNOWN", [
                "Joint-limit telemetry is missing. Physical and safe limits cannot be verified."
            ])

    @staticmethod
    def _configure_table(table):
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        table.verticalHeader().setVisible(False)
        table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        table.horizontalHeader().setMinimumHeight(32)
        table.verticalHeader().setDefaultSectionSize(29)
        table.setAlternatingRowColors(True)

    @staticmethod
    def _set_cell(table, row, column, value):
        item = table.item(row, column)
        if item is None:
            item = QTableWidgetItem()
            table.setItem(row, column, item)
        item.setText(str(value))

    @staticmethod
    def _fmt(value, digits=3):
        if value is None:
            return "--"
        try:
            number = float(value)
            return f"{number:.{digits}f}" if math.isfinite(number) else "--"
        except (TypeError, ValueError):
            return "--"

    def browse_csv(self):
        filename, _ = QFileDialog.getOpenFileName(
            self, "Select OpenArmX CSV trajectory",
            str(self.csv_path.parent), "CSV files (*.csv);;All files (*)"
        )
        if filename:
            self.csv_path = Path(filename)
            self.csv_path_label.setText(str(self.csv_path))
            self.load_csv_table()

    def load_csv_table(self):
        required = ["t", "x", "y", "z", "qx", "qy", "qz", "qw", "group_id"]
        try:
            with self.csv_path.open("r", newline="", encoding="utf-8-sig") as file:
                reader = csv.DictReader(file)
                if not reader.fieldnames:
                    raise RuntimeError("CSV header is missing")
                missing = [name for name in required if name not in reader.fieldnames]
                if missing:
                    raise RuntimeError(f"Missing CSV columns: {missing}")
                rows = []
                for line, raw in enumerate(reader, start=2):
                    row = {"line": line, "group_id": str(raw["group_id"])}
                    for key in ("t",) + self.POSE_FIELDS:
                        value = float(raw[key])
                        if not math.isfinite(value):
                            raise ValueError(f"Non-finite {key} at line {line}")
                        row[key] = value
                    rows.append(row)
            if not rows:
                raise RuntimeError("CSV contains no waypoints")
            self.csv_rows = rows
            self.waypoint_table.setRowCount(len(rows))
            for index, row in enumerate(rows):
                values = [
                    index + 1, row["group_id"], self._fmt(row["t"], 3),
                    *[self._fmt(row[key], 6) for key in self.POSE_FIELDS]
                ]
                for column, value in enumerate(values):
                    self.waypoint_table.setItem(index, column, QTableWidgetItem(str(value)))
            self.csv_summary.setText(
                f"LOADED: {len(rows)} WAYPOINTS  /  "
                f"{len(set(row['group_id'] for row in rows))} GROUPS  /  "
                f"{self.csv_path.name}"
            )
            self.csv_path_label.setText(str(self.csv_path))
        except Exception as exc:
            self.csv_rows = []
            self.waypoint_table.setRowCount(0)
            self.csv_summary.setText(f"CSV LOAD ERROR: {exc}")

    def begin_player_session(self):
        """Reset all status/progress state for every newly launched CSV run."""
        # Stop any previous topic echo first. A new player run must get a fresh
        # subscriber and must never consume queued output from the previous run.
        # Keep the subscriber alive across sessions; only discard queued
        # samples so a new run can receive its first message immediately.
        while True:
            try:
                self.telemetry_queue.get_nowait()
            except queue.Empty:
                break

        self.session_fault_recorded = False
        self.telemetry_session_started_at = time.time()
        self.last_telemetry = None
        self.telemetry_buffer = ""
        # The launch callback is invoked after QProcess.start(); mark this
        # session active so the polling timer does not perform a second reset.
        self.player_was_running = True

        self.telemetry_status.setText("PLAYER STARTED / WAITING FOR NEW TELEMETRY")
        self.telemetry_status.setStyleSheet(f"color: {COLORS['cyan']};")
        self.stage_label.setText("STAGE: INITIALIZING")
        self.progress_bar.setValue(0)
        self.progress_label.setText("0 / 0 WAYPOINTS")
        self.current_point_label.setText("GROUP --  /  WAYPOINT --  /  CSV LINE --  /  INDEX --")
        self.player_config_summary.setText("PLAYER RUNTIME CONFIG: WAITING FOR THIS RUN")
        self._set_health_state("UNKNOWN", [
            "A new CSV player session has started.",
            "Waiting for fresh telemetry from this execution."
        ])
        for table in (self.joint_table, self.tcp_table, self.correction_table):
            for row in range(table.rowCount()):
                for column in range(1, table.columnCount()):
                    self._set_cell(table, row, column, "--")
        self.joint_alarm_rows = set()
        self.joint_alarm_phase = False
        self.joint_row_severity = {}
        self.joint_limit_excess = {}
        self.joint_feedback_source_label.setText(
            "FEEDBACK SOURCE: /joint_states  |  WAITING FOR FRESH ROS JOINTSTATE"
        )
        self._render_joint_alarm_rows()
        self.tcp_panel.heading.setText("WAYPOINT -- / --")
        self.tcp_alarm_rows = set()
        self.tcp_alarm_phase = False
        self._render_tcp_alarm_rows()
        self.servo_display_snapshot = None
        self.last_followed_waypoint_row = -1
        for row in range(self.servo_result_table.rowCount()):
            for column in range(1, self.servo_result_table.columnCount()):
                self._set_cell(self.servo_result_table, row, column, "--")
        self.tcp_error_summary.setText("POSITION ERROR: -- mm  |  ORIENTATION ERROR: -- deg")
        self.servo_result_label.setText(
            "POST-SERVO TCP POSE / CHANGE  |  NONZERO COMMANDS SENT: 0"
        )
        self.servo_command_frame_label.setText("COMMAND FRAME: --")
        self.detail_text.setPlainText(
            "NEW CSV SESSION\nPrevious live error display cleared. "
            "Persistent ERROR HISTORY is retained."
        )

    def _start_telemetry_reader(self):
        existing = self.telemetry_process
        if existing is not None and existing.poll() is None:
            return
        if time.monotonic() < self.telemetry_reader_retry_at:
            return
        command = (
            "source /opt/ros/humble/setup.bash && "
            "source ~/openarmx_ws/install/setup.bash && "
            f"ros2 topic echo {self.TELEMETRY_TOPIC} std_msgs/msg/String --field data"
        )
        try:
            process = subprocess.Popen(
                ["bash", "-lc", command],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except OSError as exc:
            self.telemetry_reader_retry_at = time.monotonic() + 2.0
            self.telemetry_status.setText(f"TELEMETRY START ERROR: {exc}")
            self.telemetry_status.setStyleSheet(f"color: {COLORS['red']};")
            return

        self.telemetry_process = process
        output_queue = self.telemetry_queue

        def pump_output():
            try:
                if process.stdout is not None:
                    for output_line in process.stdout:
                        try:
                            output_queue.put_nowait(output_line)
                        except queue.Full:
                            try:
                                output_queue.get_nowait()
                            except queue.Empty:
                                pass
                            try:
                                output_queue.put_nowait(output_line)
                            except queue.Full:
                                pass
            except (OSError, ValueError):
                pass

        self.telemetry_thread = threading.Thread(
            target=pump_output,
            name="openarmx-telemetry-reader",
            daemon=True,
        )
        self.telemetry_thread.start()
        # If ros2 topic echo exits immediately, wait briefly before retrying;
        # while it is alive the monitor leaves this subscriber untouched.
        self.telemetry_reader_retry_at = time.monotonic() + 1.0

    def _stop_telemetry_reader(self):
        process = self.telemetry_process
        self.telemetry_process = None
        if process is None:
            return
        # Popen starts a dedicated session, so stop the whole ros2 topic-echo
        # process group rather than leaving its child behind.
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        except OSError:
            try:
                process.terminate()
            except OSError:
                pass
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (ProcessLookupError, OSError):
                try:
                    process.kill()
                except OSError:
                    pass
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pass

    def _monitor_player(self):
        # The reader thread never touches Qt. Drain its queue here so all
        # parsing and widget updates happen in the GUI thread.
        self._read_telemetry()
        player = self.robot_control_page.csv_process if self.robot_control_page else None
        running = player is not None and player.state() != QProcess.ProcessState.NotRunning
        if running and not self.player_was_running:
            self.last_telemetry = None
            self.telemetry_buffer = ""
            while True:
                try:
                    self.telemetry_queue.get_nowait()
                except queue.Empty:
                    break
            self.telemetry_status.setText("PLAYER RUNNING  /  WAITING FOR FIRST TELEMETRY")
            self.stage_label.setText("STAGE: --")
            self.player_config_summary.setText("PLAYER RUNTIME CONFIG: WAITING FOR TELEMETRY")
        self.player_was_running = running
        echo_running = (
            self.telemetry_process is not None
            and self.telemetry_process.poll() is None
        )
        if not echo_running and time.monotonic() >= self.telemetry_reader_retry_at:
            # Reconnect even after player exit: its final ERROR snapshot may
            # still be waiting on DDS. The reader is not stopped on completion.
            self._start_telemetry_reader()
            if running:
                self.telemetry_status.setText("PLAYER RUNNING  /  CONNECTING TELEMETRY")
        if not running and self.last_telemetry is None:
            self.telemetry_status.setText("PLAYER TELEMETRY: WAITING FOR CSV PLAYER")

        if self.last_telemetry is not None:
            age = time.time() - float(self.last_telemetry.get("timestamp", 0.0))
            stage = str(self.last_telemetry.get("stage") or "").strip().upper()
            playback_finished = (
                "PLAYBACK_FINISHED" in stage
                or stage in {"FINISHED", "COMPLETED", "COMPLETE"}
            )
            stop_hold_confirmed = "STOP_HOLD_CONFIRMED" in stage
            error_stage = stage.startswith("ERROR")
            terminal_stage = playback_finished or stop_hold_confirmed or error_stage

            # A completed, deliberately stopped, or failed player intentionally
            # stops publishing after its final snapshot. Preserve the failure
            # state instead of replacing it with a misleading TELEMETRY STALE.
            if error_stage:
                self.telemetry_status.setText("PLAYBACK FAILED  /  DIAGNOSTICS SAVED")
                self.telemetry_status.setStyleSheet(f"color: {COLORS['red']};")
            elif age > 2.0 and not terminal_stage:
                self.telemetry_status.setText(f"TELEMETRY STALE  /  {age:.1f}s")
                self.telemetry_status.setStyleSheet(f"color: {COLORS['red']};")
                self._set_health_state("CRITICAL", [
                    f"Robot telemetry has stopped updating ({age:.1f} seconds old).",
                    "The player has not reported a completed playback stage. Check the CSV player process, ROS topic connection, and robot feedback before continuing."
                ])
            elif stop_hold_confirmed:
                self.telemetry_status.setText("STOPPED  /  HOLD POSE CONFIRMED")
                self.telemetry_status.setStyleSheet(f"color: {COLORS['yellow']};")
            elif playback_finished:
                completed = int(self.last_telemetry.get("completed") or 0)
                total = int(self.last_telemetry.get("total") or 0)
                self.telemetry_status.setText(
                    f"PLAYBACK COMPLETE  /  {completed} OF {total} WAYPOINTS"
                )
                self.telemetry_status.setStyleSheet(f"color: {COLORS['green']};")
            elif running:
                self.telemetry_status.setStyleSheet(f"color: {COLORS['green']};")

    def _read_telemetry(self):
        while True:
            try:
                line = self.telemetry_queue.get_nowait()
            except queue.Empty:
                break
            line = str(line).strip()
            if not line:
                continue
            json_start = line.find("{")
            json_end = line.rfind("}")
            if json_start < 0 or json_end <= json_start:
                continue
            try:
                payload = json.loads(line[json_start:json_end + 1])
            except (json.JSONDecodeError, TypeError, ValueError):
                continue
            if isinstance(payload, dict) and "stage" in payload:
                # Ignore delayed output from a previous run. Player timestamps
                # are Unix time.time() values generated on this same host.
                stamp = payload.get("timestamp")
                if stamp is not None:
                    try:
                        if float(stamp) < self.telemetry_session_started_at - 0.25:
                            continue
                    except (TypeError, ValueError):
                        continue
                self.last_telemetry = payload
                try:
                    self.update_telemetry(payload)
                except Exception as exc:
                    # A malformed optional telemetry field must never terminate
                    # the entire Robot Control Station.
                    self.telemetry_status.setText(f"TELEMETRY DATA ERROR: {exc}")
                    self.telemetry_status.setStyleSheet(f"color: {COLORS['orange']};")
                    print(f"[ROBOT STATUS] TELEMETRY UPDATE ERROR: {exc}", flush=True)

    def _telemetry_error(self, error):
        self.telemetry_status.setText(f"TELEMETRY PROCESS ERROR: {error}")
        self.telemetry_status.setStyleSheet(f"color: {COLORS['red']};")

    def update_telemetry(self, data):
        player_csv = data.get("csv_path")
        if player_csv:
            player_path = Path(player_csv).expanduser()
            try:
                paths_differ = player_path.resolve() != self.csv_path.resolve()
            except OSError:
                paths_differ = str(player_path) != str(self.csv_path)
            if paths_differ and player_path.is_file():
                self.csv_path = player_path
                self.csv_path_label.setText(str(self.csv_path))
                self.load_csv_table()

        stage = data.get("stage", "--")
        mode = "REAL EXECUTION" if data.get("execute_enabled") else "DRY RUN"
        self._update_config_display(data.get("config"), data.get("config_path"), runtime=True)
        self._evaluate_robot_health(data)
        self.telemetry_status.setText(f"LIVE TELEMETRY  /  {mode}")
        self.telemetry_status.setStyleSheet(f"color: {COLORS['green']};")
        self.stage_label.setText(f"STAGE: {stage}")
        waypoint_number = int(data.get("csv_index") or data.get("waypoint_index") or 0)
        waypoint_total = int(data.get("total") or 0)
        self.tcp_panel.heading.setText(
            f"WAYPOINT {waypoint_number} / {waypoint_total}"
        )

        total = int(data.get("total") or 0)
        completed = int(data.get("completed") or 0)
        progress = float(data.get("progress") or 0.0)
        self.progress_bar.setValue(int(max(0.0, min(100.0, progress)) * 10))
        self.progress_label.setText(f"{completed} / {total} WAYPOINTS")
        self.current_point_label.setText(
            f"GROUP {data.get('group_id', '--')}  /  "
            f"WAYPOINT {data.get('waypoint_index', '--')}  /  "
            f"CSV LINE {data.get('csv_line', '--')}  /  "
            f"INDEX {data.get('csv_index', '--')}"
        )

        actual_joints = data.get("joint_actual_rad") or {}
        target_joints = data.get("joint_target_rad") or {}
        joint_errors = data.get("joint_error_rad") or {}
        joint_states = data.get("joint_limit_state") or {}
        feedback_age = data.get("joint_feedback_age_sec")
        feedback_fresh = data.get("joint_feedback_fresh")
        feedback_publishers = data.get("joint_feedback_publishers") or []
        feedback_stamp = data.get("joint_feedback_stamp")
        publisher_text = ", ".join(feedback_publishers) if feedback_publishers else "publisher not identified"
        age_text = f"{float(feedback_age):.3f}s" if feedback_age is not None else "unknown"
        freshness_text = "FRESH" if feedback_fresh is True else "STALE / UNVERIFIED"
        feedback_source_text = (
            f"RAW ROS FEEDBACK: /joint_states  |  AGE: {age_text}  |  {freshness_text}\n"
            f"PUBLISHER NODE(S): {publisher_text}  |  MSG STAMP: {feedback_stamp or 'not supplied'}"
        )
        self.joint_feedback_source_label.setText(feedback_source_text)
        alarm_rows = set()
        self.joint_row_severity = {}
        self.joint_limit_excess = {}
        for row, name in enumerate(self.JOINT_NAMES):
            state = joint_states.get(name) or {}
            actual = actual_joints.get(name, state.get("actual_rad"))
            planned = target_joints.get(name)
            if planned is None:
                planned = state.get("target_rad")
            error = joint_errors.get(name)
            if error is None:
                error = state.get("error_rad")
            physical_low = state.get("physical_lower_rad")
            physical_high = state.get("physical_upper_rad")
            safe_low = state.get("safe_lower_rad")
            safe_high = state.get("safe_upper_rad")

            # Signed tracking error is PLAN - ACTUAL, in radians.
            self._set_cell(self.joint_table, row, 1, self._fmt(planned, 3))
            self._set_cell(self.joint_table, row, 2, self._fmt(actual, 3))
            self._set_cell(self.joint_table, row, 3, self._fmt(error, 3))
            safe_text = (
                f"[{self._fmt(safe_low, 3)}, {self._fmt(safe_high, 3)}]"
                if safe_low is not None and safe_high is not None else "--"
            )
            physical_text = (
                f"[{self._fmt(physical_low, 3)}, {self._fmt(physical_high, 3)}]"
                if physical_low is not None and physical_high is not None else "--"
            )
            self._set_cell(self.joint_table, row, 4, safe_text)
            self._set_cell(self.joint_table, row, 5, physical_text)

            actual_outside_physical = (
                actual is not None and physical_low is not None and physical_high is not None
                and (float(actual) < float(physical_low) - 1e-6
                     or float(actual) > float(physical_high) + 1e-6)
            )
            actual_outside_safe = (
                actual is not None and safe_low is not None and safe_high is not None
                and (float(actual) < float(safe_low) - 1e-6
                     or float(actual) > float(safe_high) + 1e-6)
            )
            trajectory_min = state.get("trajectory_min_rad")
            trajectory_max = state.get("trajectory_max_rad")
            plan_outside_safe = (
                safe_low is not None and safe_high is not None and (
                    (planned is not None and (
                        float(planned) < float(safe_low) - 1e-6
                        or float(planned) > float(safe_high) + 1e-6
                    ))
                    or (trajectory_min is not None and float(trajectory_min) < float(safe_low) - 1e-6)
                    or (trajectory_max is not None and float(trajectory_max) > float(safe_high) + 1e-6)
                    or bool(state.get("plan_limit_violation"))
                )
            )

            def range_excess(value, lower, upper):
                if value is None or lower is None or upper is None:
                    return 0.0
                return max(float(lower) - float(value), float(value) - float(upper), 0.0)

            actual_excess = max(
                range_excess(actual, safe_low, safe_high),
                range_excess(actual, physical_low, physical_high)
            )
            # Check both the displayed PLAN endpoint and the complete planned
            # trajectory envelope. A path can exceed a limit even when its
            # final waypoint happens to return inside the allowed range.
            plan_excess = max(
                range_excess(planned, safe_low, safe_high),
                range_excess(trajectory_min, safe_low, safe_high),
                range_excess(trajectory_max, safe_low, safe_high),
                float(state.get("plan_limit_excess_rad") or 0.0),
            )
            actual_excess = max(
                actual_excess,
                float(state.get("actual_limit_excess_rad") or 0.0),
            )
            joint_excess = max(actual_excess, plan_excess)
            if joint_excess > 1e-6:
                self.joint_limit_excess[row] = joint_excess

            if actual_outside_physical:
                status, severity = "PHYSICAL LIMIT EXCEEDED", "critical"
            elif actual_outside_safe:
                status, severity = "ACTUAL OUTSIDE SAFE RANGE", "warning"
            elif plan_outside_safe:
                status, severity = "PLAN TRAJECTORY OUTSIDE SAFE", "critical"
            elif actual is None:
                status, severity = "NO FEEDBACK", "unknown"
            elif feedback_fresh is not True:
                status, severity = "STALE FEEDBACK", "unknown"
            elif planned is None:
                status, severity = "NO PLAN", "unknown"
            else:
                status, severity = "IN RANGE", "normal"
            self.joint_row_severity[row] = severity

            tooltip = (
                f"Joint: {name}\n"
                f"SAFE range (physical limits adjusted by configured margin): "
                f"[{self._fmt(safe_low, 3)}, {self._fmt(safe_high, 3)}] rad\n"
                f"PHYSICAL range: [{self._fmt(physical_low, 3)}, {self._fmt(physical_high, 3)}] rad\n"
                f"Plan endpoint: {self._fmt(planned, 5)} rad\n"
                f"Plan trajectory min/max: {self._fmt(trajectory_min, 3)} / {self._fmt(trajectory_max, 3)} rad\n"
                f"PLAN LIMIT EXCESS: {self._fmt(plan_excess, 3)} rad\n"
                f"ACTUAL LIMIT EXCESS: {self._fmt(actual_excess, 3)} rad\n"
                f"Actual: {self._fmt(actual, 3)} rad\n"
                f"Feedback topic: /joint_states; age: {age_text}; freshness: {freshness_text}; publishers: {publisher_text}\n"
                f"Error (PLAN - ACTUAL): {self._fmt(error, 3)} rad"
            )
            for column in range(self.joint_table.columnCount()):
                item = self.joint_table.item(row, column)
                if item is not None:
                    item.setToolTip(tooltip)
                    if column != 0:
                        self._color_cell(self.joint_table, row, column, severity)
        if self.joint_limit_excess:
            worst_joint_row = max(
                self.joint_limit_excess,
                key=self.joint_limit_excess.get
            )
            alarm_rows.add(worst_joint_row)
            worst_joint_name = self.JOINT_NAMES[worst_joint_row]
            worst_excess = self.joint_limit_excess[worst_joint_row]
            self.joint_feedback_source_label.setText(
                feedback_source_text
                + f"\nLIMIT ALARM: MOTOR {worst_joint_row + 1} / "
                + f"{worst_joint_name} / MAX RANGE EXCESS {worst_excess:.6f} rad"
            )
        self.joint_alarm_rows = alarm_rows
        self._render_joint_alarm_rows()

        target = data.get("target_pose")
        actual = data.get("actual_pose")
        config = data.get("config") or {}
        position_tolerance = float(
            data.get("position_tolerance_m", config.get("position_tolerance", 0.005))
        )
        orientation_tolerance = float(
            data.get("orientation_tolerance_rad", config.get("orientation_tolerance", math.radians(3.0)))
        )
        position_errors = data.get("position_error_xyz_m")
        quaternion_errors = data.get("quaternion_component_error")
        orientation_error = data.get("orientation_error_rad")
        alarm_rows = set()
        position_alarm_candidates = []
        for row, field in enumerate(self.POSE_FIELDS):
            tv = target[row] if isinstance(target, list) and len(target) == 7 else None
            av = actual[row] if isinstance(actual, list) and len(actual) == 7 else None
            if row < 3:
                error = (
                    float(position_errors[row])
                    if isinstance(position_errors, list) and len(position_errors) == 3
                    else (av - tv if tv is not None and av is not None else None)
                )
                err_text = self._fmt(error * 1 if error is not None else None, 0)
                if error is not None:
                    err_text += " mm"
                    if abs(error) > position_tolerance:
                        position_alarm_candidates.append((abs(error), row))
            else:
                qerror = (
                    quaternion_errors[row - 3]
                    if isinstance(quaternion_errors, list) and len(quaternion_errors) == 4
                    else None
                )
                err_text = self._fmt(qerror, 1)
            self._set_cell(self.tcp_table, row, 1, self._fmt(tv, 3))
            self._set_cell(self.tcp_table, row, 2, self._fmt(av, 3))
            self._set_cell(self.tcp_table, row, 3, err_text)

        # Position tolerance is checked per axis; blink only the worst XYZ component.
        if position_alarm_candidates:
            alarm_rows.add(max(position_alarm_candidates)[1])

        # Geodesic orientation error is authoritative; blink only the largest
        # quaternion component when the orientation tolerance is exceeded.
        if (
            orientation_error is not None
            and abs(float(orientation_error)) > orientation_tolerance
            and isinstance(quaternion_errors, list)
            and len(quaternion_errors) == 4
        ):
            magnitudes = [abs(float(value)) for value in quaternion_errors]
            largest_index = max(range(4), key=lambda index: magnitudes[index])
            if magnitudes[largest_index] > 0.0:
                alarm_rows.add(largest_index + 3)
        self.tcp_alarm_rows = alarm_rows
        self._render_tcp_alarm_rows()
        for row in range(self.tcp_table.rowCount()):
            if row not in self.tcp_alarm_rows:
                item = self.tcp_table.item(row, 3)
                if item is not None:
                    try:
                        value = float(item.text().split()[0])
                    except (ValueError, IndexError):
                        self._color_cell(self.tcp_table, row, 3, "unknown")
                    else:
                        if abs(value) < 1e-12:
                            self._color_cell(self.tcp_table, row, 3, "normal")
                        elif value > 0.0:
                            item.setBackground(QColor("#4A2D0A"))
                            item.setForeground(QColor("#FFC36B"))
                        else:
                            item.setBackground(QColor("#102E49"))
                            item.setForeground(QColor("#75D0FF"))

        pe = data.get("position_error_m")
        oe = data.get("orientation_error_rad")
        self.tcp_error_summary.setText(
            f"POSITION ERROR: {self._fmt(pe * 1000.0 if pe is not None else None, 0)} mm"
            f"  |  ORIENTATION ERROR: {self._fmt(math.degrees(oe) if oe is not None else None, 1)} deg"
        )

        current_linear = data.get("linear_correction_mps")
        current_angular = data.get("angular_correction_rps")
        linear = data.get("last_servo_linear_command_mps")
        angular = data.get("last_servo_angular_command_rps")
        command_frame = data.get("servo_command_frame") or "--"
        self.servo_command_frame_label.setText(
            f"TWISTSTAMPED COMMAND FRAME: {command_frame}  |  "
            "VALUES ARE THE LAST NONZERO COMMAND ACTUALLY PUBLISHED"
        )
        if not isinstance(linear, list) or len(linear) != 3:
            linear = [None] * 3
        if not isinstance(angular, list) or len(angular) != 3:
            angular = [None] * 3
        if not isinstance(current_linear, list) or len(current_linear) != 3:
            current_linear = [None] * 3
        if not isinstance(current_angular, list) or len(current_angular) != 3:
            current_angular = [None] * 3
        for row in range(3):
            current, sent = current_linear[row], linear[row]
            self._set_cell(self.correction_table, row, 1,
                self._fmt(current * 1000.0 if current is not None else None, 3))
            self._set_cell(self.correction_table, row, 2,
                self._fmt(sent * 1000.0 if sent is not None else None, 3))
        for row in range(3):
            current, sent = current_angular[row], angular[row]
            self._set_cell(self.correction_table, row + 3, 1,
                self._fmt(math.degrees(current) if current is not None else None, 3))
            self._set_cell(self.correction_table, row + 3, 2,
                self._fmt(math.degrees(sent) if sent is not None else None, 3))

        servo_before = data.get("servo_before_pose")
        servo_after = data.get("servo_after_pose")
        servo_current = data.get("servo_current_pose")
        servo_delta = data.get("servo_pose_delta")
        servo_performed = bool(data.get("servo_correction_performed"))
        servo_command_count = int(data.get("servo_command_count") or 0)
        stage = str(data.get("stage") or "UNKNOWN")
        if not bool(data.get("execute_enabled")):
            servo_state = "DRY RUN - SERVO SKIPPED"
        elif servo_performed and servo_command_count > 0:
            servo_state = "SERVO STARTED - NONZERO COMMANDS SENT"
        elif servo_performed:
            pe_now = data.get("position_error_m")
            oe_now = data.get("orientation_error_rad")
            pos_tol = float(data.get("position_tolerance_m") or 0.005)
            ori_tol = float(data.get("orientation_tolerance_rad") or math.radians(3.0))
            if (
                pe_now is not None and oe_now is not None
                and float(pe_now) <= pos_tol and float(oe_now) <= ori_tol
            ):
                servo_state = "ALREADY WITHIN TOLERANCE - ZERO COMMAND EXPECTED"
            else:
                servo_state = "SERVO STARTED - NO NONZERO COMMAND (CHECK GAIN / TF / STATUS)"
        else:
            servo_state = f"SERVO NOT STARTED ({stage})"
        self.servo_result_label.setText(
            "POST-SERVO TCP POSE / CHANGE  |  "
            f"{servo_state}  |  NONZERO COMMANDS: {servo_command_count}"
        )
        # Keep the last complete Servo result visible between waypoints.
        # During an active correction, replace AFTER/DELTA with the live measured
        # TCP pose and its displacement from the captured BEFORE pose.
        valid_pose = lambda value: isinstance(value, list) and len(value) == 7
        if valid_pose(servo_before):
            if stage == "SERVO_CORRECTION" or valid_pose(servo_after):
                after_for_display = (
                    servo_current if stage == "SERVO_CORRECTION" and valid_pose(servo_current)
                    else servo_after
                )
                if valid_pose(after_for_display):
                    self.servo_display_snapshot = {
                        "before": list(servo_before),
                        "after": list(after_for_display),
                        "delta": (
                            list(servo_delta)
                            if after_for_display is servo_after and valid_pose(servo_delta)
                            else [
                                float(after_for_display[i]) - float(servo_before[i])
                                for i in range(3)
                            ] + [
                                float(
                                    (-after_for_display[i] if sum(
                                        float(a) * float(b)
                                        for a, b in zip(servo_before[3:7], after_for_display[3:7])
                                    ) < 0.0 else after_for_display[i]) - float(servo_before[i])
                                )
                                for i in range(3, 7)
                            ]
                        ),
                    }
        snapshot = self.servo_display_snapshot or {}
        display_before = snapshot.get("before")
        display_after = snapshot.get("after")
        display_delta = snapshot.get("delta")
        for row, field in enumerate(self.POSE_FIELDS):
            before = display_before[row] if valid_pose(display_before) else None
            after = display_after[row] if valid_pose(display_after) else None
            delta = display_delta[row] if valid_pose(display_delta) else None
            if row < 3:
                before_text = self._fmt(before * 1000.0 if before is not None else None, 2)
                after_text = self._fmt(after * 1000.0 if after is not None else None, 2)
                delta_text = self._fmt(delta * 1000.0 if delta is not None else None, 2)
                if before is not None: before_text += " mm"
                if after is not None: after_text += " mm"
                if delta is not None: delta_text += " mm"
            else:
                before_text = self._fmt(before, 3)
                after_text = self._fmt(after, 3)
                delta_text = self._fmt(delta, 3)
            self._set_cell(self.servo_result_table, row, 1, before_text)
            self._set_cell(self.servo_result_table, row, 2, after_text)
            self._set_cell(self.servo_result_table, row, 3, delta_text)

        fault = data.get("fault") if isinstance(data.get("fault"), dict) else None
        if fault and not self.session_fault_recorded:
            self.session_fault_recorded = True
        details = [
            f"CSV: {data.get('csv_path', '--')}",
            f"CONFIG: {data.get('config_path', self.config_path)}",
            f"MODE: {mode}",
            f"STAGE: {stage}",
            "TCP FEEDBACK FRAME: world -> openarmx_left_hand_tcp",
            f"SERVO STATUS: {data.get('servo_status') if data.get('servo_status') is not None else 'NOT RECEIVED'}",
            f"LAST ERROR: {data.get('last_error') or '--'}",
            "JOINT ERROR: planned MoveIt endpoint minus current /joint_states feedback.",
            "TCP SIGNED XYZ ERROR = ACTUAL - TARGET: positive means overshoot; negative means short of target.",
            f"POSITION TOLERANCE: {position_tolerance * 1000.0:.2f} mm per XYZ axis.",
            f"ORIENTATION TOLERANCE: {math.degrees(orientation_tolerance):.3f} deg geodesic quaternion error.",
            "Quaternion component rows show sign-aligned ACTUAL - TARGET differences; the largest components blink when orientation tolerance is exceeded.",
            "Servo table reports the last non-zero TwistStamped command actually published, expressed in the command frame.",
            "JOINT ACTUAL values are copied from the latest ROS sensor_msgs/JointState on /joint_states; publisher names and message age are shown above. This topic can be supplied by hardware or simulation, so verify the publisher node before treating it as physical hardware feedback."
        ]
        if fault:
            self.fault_history_count.setText(
                f"SAVED FAULTS: {self.FAULT_HISTORY_PATH.read_text(encoding='utf-8').count(chr(10)) if self.FAULT_HISTORY_PATH.is_file() else 0}"
            )
            details.extend([
                "",
                "========== FAILURE DIAGNOSTICS ==========",
                f"TYPE: {fault.get('type', '--')}",
                f"ROOT CAUSE: {fault.get('message', data.get('last_error', '--'))}",
            ])
            for item in fault.get("joints") or []:
                name = str(item.get("joint") or "UNKNOWN")
                details.append(
                    f"{name}: PLAN [{self._fmt(item.get('trajectory_min_rad'), 3)}, "
                    f"{self._fmt(item.get('trajectory_max_rad'), 3)}] rad | "
                    f"ALLOWED [{self._fmt(item.get('allowed_lower_rad'), 3)}, "
                    f"{self._fmt(item.get('allowed_upper_rad'), 3)}] rad | "
                    f"EXCESS LOW/HIGH [{self._fmt(item.get('lower_excess_rad'), 3)}, "
                    f"{self._fmt(item.get('upper_excess_rad'), 3)}] rad"
                )
            details.append(
                "TCP AT FAILURE: TARGET="
                f"{target if isinstance(target, list) else '--'} | "
                f"ACTUAL={actual if isinstance(actual, list) else '--'}"
            )
        self.detail_text.setPlainText("\n".join(details))

        # csv_line is the original physical file line, so it remains
        # authoritative even when the player groups non-contiguous IDs.
        csv_line = int(data.get("csv_line") or 0)
        row_index = csv_line - 2 if csv_line >= 2 else -1
        if 0 <= row_index < self.waypoint_table.rowCount():
            self.waypoint_table.selectRow(row_index)
            # Keep the active waypoint pinned to the fifth visible row on
            # every telemetry update, even if the operator scrolls manually.
            self.waypoint_table.verticalScrollBar().setValue(
                max(0, row_index - 4)
            )
            self.last_followed_waypoint_row = row_index

    def show_fault_history(self):
        path = self.FAULT_HISTORY_PATH
        records = []
        if path.is_file():
            try:
                with path.open("r", encoding="utf-8") as stream:
                    for line in stream:
                        try:
                            item = json.loads(line)
                            if isinstance(item, dict):
                                records.append(item)
                        except (json.JSONDecodeError, TypeError):
                            continue
            except OSError as exc:
                QMessageBox.critical(self, "Error History Read Failed", str(exc))
                return

        self.fault_history_count.setText(f"SAVED FAULTS: {len(records)}")
        dialog = QDialog(self)
        dialog.setWindowTitle("OPENARMX — PERSISTENT ERROR HISTORY")
        dialog.resize(1050, 720)
        layout = QVBoxLayout(dialog)
        viewer = QPlainTextEdit(dialog)
        viewer.setReadOnly(True)
        viewer.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        if not records:
            viewer.setPlainText("NO SAVED ERROR RECORDS")
        else:
            blocks = []
            for index, record in enumerate(records, start=1):
                item = record.get("telemetry") or record
                stamp = item.get("timestamp") or record.get("recorded_at")
                when = datetime.fromtimestamp(float(stamp)).astimezone().isoformat(
                    timespec="seconds"
                ) if stamp else "TIME UNKNOWN"
                fault = item.get("fault") or {}
                blocks.append(
                    f"========== FAULT {index} / {len(records)} ==========\n"
                    f"TIME: {when}\n"
                    f"STAGE: {item.get('stage', '--')}\n"
                    f"MODE: {'REAL EXECUTION' if item.get('execute_enabled') else 'DRY RUN'}\n"
                    f"CSV: {item.get('csv_path', '--')}\n"
                    f"ERROR: {item.get('last_error') or fault.get('message', '--')}\n"
                    f"FAULT TYPE: {fault.get('type', '--')}\n"
                    f"FAULT DETAILS: {json.dumps(fault, ensure_ascii=False, indent=2)}\n"
                    f"JOINT ACTUAL: {json.dumps(item.get('joint_actual_rad') or {}, ensure_ascii=False)}\n"
                    f"JOINT TARGET: {json.dumps(item.get('joint_target_rad') or {}, ensure_ascii=False)}\n"
                    f"JOINT ERROR: {json.dumps(item.get('joint_error_rad') or {}, ensure_ascii=False)}\n"
                    f"JOINT LIMIT STATE: {json.dumps(item.get('joint_limit_state') or {}, ensure_ascii=False)}\n"
                    f"TARGET TCP: {json.dumps(item.get('target_pose'), ensure_ascii=False)}\n"
                    f"ACTUAL TCP: {json.dumps(item.get('actual_pose'), ensure_ascii=False)}\n"
                    f"POSITION ERROR (m): {item.get('position_error_m')}\n"
                    f"ORIENTATION ERROR (rad): {item.get('orientation_error_rad')}\n"
                    f"PLAYER TRACEBACK: {record.get('exception_traceback', '--')}\n"
                    f"RECENT TELEMETRY SAMPLES: {len(record.get('recent_telemetry') or [])}\n"
                    f"RECENT TELEMETRY DETAIL: {json.dumps(record.get('recent_telemetry') or [], ensure_ascii=False, indent=2)}\n"
                )
            viewer.setPlainText("\n".join(blocks))
        layout.addWidget(viewer, 1)
        close_button = QPushButton("CLOSE")
        close_button.clicked.connect(dialog.accept)
        layout.addWidget(close_button)
        dialog.exec()

    def shutdown(self):
        if hasattr(self, "monitor_timer"):
            self.monitor_timer.stop()
        self._stop_telemetry_reader()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)


# ============================================================
# PAGE 04 - PARAMETERS
# ============================================================

class ParametersPage(QWidget):

    WORKSPACE = Path.home() / "openarmx_ws"
    PARAM_DIR = Path.home() / ".config" / "openarmx_control_station" / "kp_kd"

    DEFAULTS = {
        "left": {
            "kp": [1000.0, 1000.0, 400.0, 400.0, 100.0, 100.0, 100.0],
            "kd": [30.0, 30.0, 15.0, 15.0, 2.5, 2.5, 2.5],
        },
        "right": {
            "kp": [1000.0, 1000.0, 400.0, 400.0, 100.0, 100.0, 100.0],
            "kd": [30.0, 30.0, 15.0, 15.0, 2.5, 2.5, 2.5],
        },
    }

    NODE_NAMES = {
        "left": "/openarmx_left_hardware_params",
        "right": "/openarmx_right_hardware_params",
    }

    def __init__(self, robot_control_page=None, device_page=None):
        super().__init__()
        self.robot_control_page = robot_control_page
        self.device_page = device_page
        self.widgets = {"left": {"kp": [], "kd": []}, "right": {"kp": [], "kd": []}}
        self.build_process = None
        self.build_pid_file = None
        self.build_exit_file = None
        self.build_source_backup = None
        self.PARAM_DIR.mkdir(parents=True, exist_ok=True)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(12, 12, 12, 12)
        outer.setSpacing(10)

        heading = QLabel("REAL ROBOT  /  MIT CONTROL GAINS")
        heading.setObjectName("Section")
        outer.addWidget(heading)

        note = QLabel(
            "KP / KD FOR ARM JOINTS J1–J7 ONLY. Values are used by the V10 hardware "
            "write() path in MIT mode. CSP mode does not use these arm gains. "
            "Gripper J8 is intentionally excluded."
        )
        note.setObjectName("Dim")
        note.setWordWrap(True)
        outer.addWidget(note)

        mode_note = QLabel(
            "DEFAULTS FROM v10_simple_hardware.cpp  |  LEFT + RIGHT ARM  |  REAL ROBOT ONLY"
        )
        mode_note.setStyleSheet(f"color: {COLORS['yellow']}; font-weight: bold;")
        outer.addWidget(mode_note)

        tables = QHBoxLayout()
        tables.setSpacing(12)
        for arm, title in (("left", "LEFT ARM"), ("right", "RIGHT ARM")):
            panel = HUDPanel(f"{title}  /  KP · KD")
            header = QGridLayout()
            header.setHorizontalSpacing(8)
            header.setVerticalSpacing(6)
            for col, label in enumerate(("JOINT", "KP", "KD")):
                item = QLabel(label)
                item.setStyleSheet(f"color: {COLORS['cyan']}; font-weight: bold;")
                header.addWidget(item, 0, col)
            for joint in range(7):
                row = joint + 1
                name = QLabel(f"J{joint + 1}")
                name.setObjectName("Dim")
                kp = QDoubleSpinBox()
                kp.setDecimals(3)
                kp.setRange(0.001, 100000.0)
                kp.setSingleStep(10.0 if joint < 4 else 1.0)
                kp.setKeyboardTracking(False)
                kp.setValue(self.DEFAULTS[arm]["kp"][joint])
                kd = QDoubleSpinBox()
                kd.setDecimals(3)
                kd.setRange(0.001, 10000.0)
                kd.setSingleStep(1.0 if joint < 4 else 0.1)
                kd.setKeyboardTracking(False)
                kd.setValue(self.DEFAULTS[arm]["kd"][joint])
                header.addWidget(name, row, 0)
                header.addWidget(kp, row, 1)
                header.addWidget(kd, row, 2)
                self.widgets[arm]["kp"].append(kp)
                self.widgets[arm]["kd"].append(kd)
            panel.add_layout(header)
            tables.addWidget(panel, 1)
        outer.addLayout(tables)

        backup_panel = HUDPanel("CONFIGURATION VERSION CONTROL")
        backup_row = QHBoxLayout()
        self.backup_combo = QComboBox()
        self.backup_combo.setMinimumWidth(260)
        backup_row.addWidget(QLabel("BACKUP VERSION"))
        backup_row.addWidget(self.backup_combo, 1)
        self.refresh_backups_button = QPushButton("REFRESH")
        self.refresh_backups_button.clicked.connect(self.refresh_backups)
        backup_row.addWidget(self.refresh_backups_button)
        backup_panel.add_layout(backup_row)

        backup_actions = QHBoxLayout()
        self.save_backup_button = QPushButton("SAVE CONFIG + BACKUP")
        self.save_backup_button.clicked.connect(self.save_config_backup)
        self.restore_button = QPushButton("RESTORE SELECTED")
        self.restore_button.clicked.connect(self.restore_selected_backup)
        backup_actions.addWidget(self.save_backup_button, 1)
        backup_actions.addWidget(self.restore_button, 1)
        backup_panel.add_layout(backup_actions)
        outer.addWidget(backup_panel)

        actions = QHBoxLayout()
        self.load_runtime_button = QPushButton("READ RUNTIME KP/KD")
        self.load_runtime_button.clicked.connect(self.load_runtime)
        self.apply_runtime_button = QPushButton("APPLY TO RUNNING HARDWARE")
        self.apply_runtime_button.setStyleSheet(
            f"color: {COLORS['cyan']}; border: 1px solid {COLORS['cyan']};"
        )
        self.apply_runtime_button.clicked.connect(self.apply_runtime)

        self.open_source_button = QPushButton("OPEN HARDWARE SOURCE")
        self.open_source_button.setStyleSheet(
            f"color: {COLORS['yellow']}; border: 1px solid {COLORS['yellow']};"
        )
        self.open_source_button.clicked.connect(self.open_hardware_source)

        self.build_button = QPushButton("BUILD HARDWARE")
        self.build_button.setStyleSheet(
            f"color: {COLORS['orange']}; border: 1px solid {COLORS['orange']};"
        )
        self.build_button.clicked.connect(self.build_config)
        self.restart_verify_button = QPushButton("RESTART REAL ROBOT + VERIFY")
        self.restart_verify_button.setStyleSheet(
            f"color: {COLORS['green']}; border: 1px solid {COLORS['green']};"
        )
        self.restart_verify_button.clicked.connect(self.restart_real_robot_and_verify)
        self.restart_verify_button.setEnabled(False)
        actions.addWidget(self.load_runtime_button, 1)
        actions.addWidget(self.apply_runtime_button, 1)
        actions.addWidget(self.open_source_button, 1)
        actions.addWidget(self.build_button, 1)
        actions.addWidget(self.restart_verify_button, 1)
        outer.addLayout(actions)

        self.status = QLabel("STATUS: LOCAL DEFAULT VALUES LOADED — NOT YET VERIFIED ON HARDWARE")
        self.status.setObjectName("Dim")
        self.status.setWordWrap(True)
        outer.addWidget(self.status)

        build_terminal_panel = HUDPanel("INTEGRATED BUILD TERMINAL")
        self.build_terminal_output = EmbeddedTerminal(self)
        self.build_terminal_output.setMinimumHeight(150)
        build_terminal_panel.add_widget(self.build_terminal_output)
        outer.addWidget(build_terminal_panel, 1)

        self.refresh_backups()
        self._log("PARAMETERS PAGE READY. Simulation configuration is intentionally not provided.")
        self._log("Runtime readback confirms ROS parameter values, not a separate motor-firmware gain feedback.")

    def _log(self, message):
        self.build_terminal_output.append_output(f"[PARAMETERS] {message}\n")
        print(f"[PARAMETERS] {message}", flush=True)

    def _values(self):
        result = {}
        for arm in ("left", "right"):
            result[arm] = {
                "kp": [w.value() for w in self.widgets[arm]["kp"]],
                "kd": [w.value() for w in self.widgets[arm]["kd"]],
            }
        return result

    def _set_values(self, values):
        for arm in ("left", "right"):
            for kind in ("kp", "kd"):
                items = values[arm][kind]
                if len(items) != 7:
                    raise ValueError(f"{arm} {kind.upper()} must contain exactly 7 values.")
                for widget, value in zip(self.widgets[arm][kind], items):
                    number = float(value)
                    if not (number > 0.0 and number < float("inf")):
                        raise ValueError(f"Invalid {arm} {kind.upper()} value: {value}")
                    widget.setValue(number)

    def _backup_path(self, timestamp):
        return self.PARAM_DIR / f"kp_kd_{timestamp}.json"

    def _write_backup(self, values, label="manual"):
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = self._backup_path(timestamp)
        payload = {
            "schema": 1,
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "label": label,
            "scope": "real_robot_mit_arm_joints_1_to_7",
            "values": values,
        }
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        self.refresh_backups()
        self._log(f"Backup created: {path.name}")
        return path

    def refresh_backups(self):
        current = self.backup_combo.currentData() if hasattr(self, "backup_combo") else None
        self.backup_combo.clear()
        files = sorted(self.PARAM_DIR.glob("kp_kd_*.json"), reverse=True)
        for path in files:
            self.backup_combo.addItem(path.name, str(path))
        if current:
            index = self.backup_combo.findData(current)
            if index >= 0:
                self.backup_combo.setCurrentIndex(index)

    def save_config_backup(self):
        try:
            path = self._write_backup(self._values(), "manual_save")
            self.status.setText(f"STATUS: CONFIGURATION BACKED UP — {path.name}")
        except Exception as exc:
            QMessageBox.critical(self, "Backup Failed", str(exc))

    def restore_selected_backup(self):
        path_text = self.backup_combo.currentData()
        if not path_text:
            QMessageBox.information(self, "No Backup", "There is no saved KP/KD backup to restore.")
            return
        path = Path(path_text)
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
            values = payload["values"]
            self._set_values(values)
            self._log(f"Loaded backup into editor: {path.name}")
            answer = QMessageBox.question(
                self, "RESTORE KP/KD CONFIGURATION",
                "The selected backup is loaded into the editor. Apply these values to the running "
                "REAL ROBOT now?\n\nThis sends dynamic ROS parameters and requires MIT mode.",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if answer == QMessageBox.StandardButton.Yes:
                self.apply_runtime()
            else:
                self.status.setText(f"STATUS: BACKUP LOADED INTO EDITOR — {path.name}")
        except Exception as exc:
            QMessageBox.critical(self, "Restore Failed", str(exc))

    def _ros_env(self):
        # Preserve the normal environment without forcing a ROS domain or
        # localhost-only mode. Remove stale inherited overrides as well.
        env = os.environ.copy()
        env.pop("ROS_DOMAIN_ID", None)
        env.pop("ROS_LOCALHOST_ONLY", None)
        return env

    def _run_ros(self, args, timeout=8):
        result = subprocess.run(
            ["bash", "-lc", "source /opt/ros/humble/setup.bash >/dev/null 2>&1 && " +
             " ".join(subprocess.list2cmdline([str(x)]) for x in args)],
            cwd=str(self.WORKSPACE),
            env=self._ros_env(),
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        if result.returncode != 0:
            raise RuntimeError((result.stderr or result.stdout or "ROS command failed").strip())
        return result.stdout.strip()

    def load_runtime(self):
        try:
            loaded = {"left": {"kp": [], "kd": []}, "right": {"kp": [], "kd": []}}
            for arm in ("left", "right"):
                for kind in ("kp", "kd"):
                    for joint in range(1, 8):
                        name = f"{kind}_joint{joint}"
                        output = self._run_ros([
                            "ros2", "param", "get", self.NODE_NAMES[arm], name
                        ])
                        value_text = output.split(":")[-1].strip()
                        loaded[arm][kind].append(float(value_text))
            self._set_values(loaded)
            self.status.setText("STATUS: RUNTIME KP/KD READBACK SUCCESSFUL — ROS PARAMETER STORE")
            self._log("Read back all 28 arm KP/KD parameters from both hardware parameter nodes.")
        except Exception as exc:
            self.status.setText("STATUS: RUNTIME READ FAILED — CHECK REAL ROBOT / ROS DOMAIN")
            self._log(f"Runtime read error: {exc}")
            QMessageBox.warning(self, "Runtime Read Failed", str(exc))

    def apply_runtime(self):
        values = self._values()
        try:
            for arm in ("left", "right"):
                for kind in ("kp", "kd"):
                    for joint, value in enumerate(values[arm][kind], start=1):
                        self._run_ros([
                            "ros2", "param", "set", self.NODE_NAMES[arm],
                            f"{kind}_joint{joint}", f"{value:.6f}"
                        ])
            # Verify parameter-store readback after all updates.
            for arm in ("left", "right"):
                for kind in ("kp", "kd"):
                    for joint, expected in enumerate(values[arm][kind], start=1):
                        actual = float(self._run_ros([
                            "ros2", "param", "get", self.NODE_NAMES[arm],
                            f"{kind}_joint{joint}"
                        ]).split(":")[-1].strip())
                        if abs(actual - expected) > 1e-5:
                            raise RuntimeError(
                                f"Readback mismatch: {arm} {kind.upper()} J{joint}: "
                                f"expected {expected}, got {actual}"
                            )
            self.status.setText(
                "STATUS: APPLIED + VERIFIED — 28 ROS PARAMETERS READ BACK (MIT MODE REQUIRED)"
            )
            self._log("All 28 runtime KP/KD parameters were set and read back successfully.")
            QMessageBox.information(
                self, "KP/KD UPDATED",
                "All 28 KP/KD ROS parameters were applied and verified by ROS parameter readback.\n\n"
                "This confirms the ROS parameter values and callback update path; it is not a "
                "separate readback from the motor firmware. Confirm the hardware is operating in MIT mode."
            )
        except Exception as exc:
            self.status.setText("STATUS: APPLY / VERIFICATION FAILED")
            self._log(f"Apply error: {exc}")
            QMessageBox.critical(self, "KP/KD Apply Failed", str(exc))

    def _find_hardware_source(self):
        source_name = "v10_simple_hardware.cpp"
        candidates = [
            self.WORKSPACE / "src" / "openarmx_hardware" / "src" / source_name,
            self.WORKSPACE / "src" / "openarmx_ros2" / "openarmx_hardware" / "src" / source_name,
        ]
        for path in candidates:
            if path.is_file():
                return path
        src_dir = self.WORKSPACE / "src"
        if src_dir.is_dir():
            matches = list(src_dir.glob(f"*/{source_name}"))
            matches += list(src_dir.glob(f"**/{source_name}"))
            for path in matches:
                if path.is_file():
                    return path
        raise FileNotFoundError(
            f"Cannot locate {source_name} under {self.WORKSPACE / 'src'}."
        )

    def _stop_reconfiguration_processes(self):
        """Request graceful shutdown; never force-kill robot or player processes."""
        stopped = []
        control = self.robot_control_page
        if control is None:
            return stopped

        for attr, label in (
            ("csv_process", "CSV SERVO PLAYER"),
            ("home_process", "BACK HOME LEFT ARM"),
            ("servo_process", "LEFT SERVO"),
            ("real_process", "REAL ROBOT"),
            ("sim_process", "SIMULATION"),
        ):
            process = getattr(control, attr, None)
            pgid = control._read_process_group(attr) or control._process_groups.get(attr)
            wrapper_pid = read_terminal_wrapper_pid(control._pid_files.get(attr))
            process_running = (
                process is not None
                and process.state() != QProcess.ProcessState.NotRunning
            )
            if not process_running and not pgid and not wrapper_pid:
                continue

            if pgid is not None and pgid > 1:
                control._signal_process_group(pgid, signal.SIGINT, label)
            elif wrapper_pid is not None:
                os.kill(wrapper_pid, signal.SIGTERM)

            if process_running and not process.waitForFinished(20000):
                raise RuntimeError(
                    f"{label} did not exit within 20 seconds. Build cancelled; "
                    "do not force-kill the process. Verify the robot is stopped."
                )
            deadline = time.monotonic() + 2.0
            while pgid and terminal_process_group_exists(pgid) and time.monotonic() < deadline:
                time.sleep(0.05)
            if pgid and terminal_process_group_exists(pgid):
                raise RuntimeError(
                    f"{label} terminal closed but process group {pgid} is still alive. "
                    "Build cancelled; verify the robot is stopped."
                )
            stopped.append(label)

        device = self.device_page
        if device is not None:
            for label, manager in (
                ("MOTOR MANAGER", device.motor_manager_process),
                ("MOTOR CALIBRATION", device.motor_process),
            ):
                if manager is None or manager.state() == QProcess.ProcessState.NotRunning:
                    continue
                manager_pgid = int(manager.processId())
                if manager_pgid > 1:
                    try:
                        os.killpg(manager_pgid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                if not manager.waitForFinished(15000):
                    raise RuntimeError(
                        f"{label} did not close after SIGINT. Build cancelled; verify it manually."
                    )
                if manager_pgid > 1 and terminal_process_group_exists(manager_pgid):
                    raise RuntimeError(
                        f"{label} process group {manager_pgid} is still alive. Build cancelled."
                    )
                stopped.append(label)
        return stopped

    def _on_build_terminal_finished(self, terminal_exit_code, exit_status):
        self.build_button.setEnabled(True)
        command_exit_code = None
        if self.build_exit_file is not None:
            try:
                command_exit_code = int(
                    Path(self.build_exit_file).read_text(encoding="utf-8").strip()
                )
            except (OSError, ValueError):
                command_exit_code = None
        if command_exit_code is None:
            command_exit_code = (
                terminal_exit_code
                if exit_status == QProcess.ExitStatus.NormalExit else 130
            )

        if command_exit_code == 0:
            self.status.setText(
                "STATUS: BUILD SUCCESS — RESTART REAL ROBOT TO LOAD COMPILED DEFAULTS"
            )
            self.restart_verify_button.setEnabled(True)
            self._log("openarmx_hardware build completed successfully.")
            QMessageBox.information(
                self, "HARDWARE BUILD COMPLETE",
                "openarmx_hardware build completed successfully.\n\n"
                "The C++ source was compiled exactly as saved; the GUI did not modify KP/KD arrays.\n"
                f"Source backup:\n{self.build_source_backup}\n\n"
                "The new compiled defaults take effect after the Real Robot hardware process is restarted. "
                "Use RESTART REAL ROBOT + VERIFY, then READ RUNTIME KP/KD. "
                "Runtime readback verifies ROS parameter values, not motor-firmware feedback."
            )
        else:
            self.status.setText(
                f"STATUS: HARDWARE BUILD FAILED / CANCELLED — EXIT {command_exit_code}"
            )
            self._log(f"Hardware build terminal exited with code {command_exit_code}.")
            QMessageBox.critical(
                self, "Hardware Build Failed",
                f"colcon build did not complete successfully. Exit code: {command_exit_code}.\n\n"
                "The edited source and pre-build backup were preserved. Review the integrated build terminal."
            )
        self.build_process = None

    def _on_build_terminal_error(self, error):
        self.build_button.setEnabled(True)
        self.status.setText(f"STATUS: BUILD TERMINAL ERROR — {error}")
        self._log(f"Build terminal error: {error}")
        self.build_process = None

    def active_process_names(self):
        process = self.build_process
        wrapper_pid = read_terminal_wrapper_pid(self.build_pid_file)
        pgid = read_terminal_pid(self.build_pid_file)
        if (
            (process is not None and process.state() != QProcess.ProcessState.NotRunning)
            or wrapper_pid is not None
            or terminal_process_group_exists(pgid)
        ):
            return ["HARDWARE BUILD"]
        return []

    def shutdown_all(self):
        process = self.build_process
        if process is None:
            return
        if process.state() != QProcess.ProcessState.NotRunning:
            pgid = int(process.processId())
            if pgid > 1:
                try:
                    os.killpg(pgid, signal.SIGINT)
                except ProcessLookupError:
                    pass
            if not process.waitForFinished(8000):
                if pgid > 1:
                    try:
                        os.killpg(pgid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                if not process.waitForFinished(2000):
                    if pgid > 1:
                        try:
                            os.killpg(pgid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                    process.waitForFinished(1000)
        self.build_process = None

    def restart_real_robot_and_verify(self):
        control = self.robot_control_page
        if control is None:
            QMessageBox.warning(self, "Robot Control Unavailable", "ROBOT CONTROL page is not connected.")
            return
        process = control.real_process
        if process is not None and process.state() != QProcess.ProcessState.NotRunning:
            QMessageBox.information(
                self, "Real Robot Already Running",
                "The Real Robot process is already running. Use READ RUNTIME KP/KD to verify it."
            )
            self.load_runtime()
            return

        # start_real_robot() includes its own explicit physical-motion confirmation.
        control.start_real_robot()
        process = control.real_process
        if process is not None and process.state() != QProcess.ProcessState.NotRunning:
            self.status.setText("STATUS: REAL ROBOT RESTARTING — RUNTIME VERIFY SCHEDULED")
            self._log("Real Robot launch requested. Waiting 25 seconds before ROS parameter readback.")
            QTimer.singleShot(25000, self.load_runtime)
        else:
            self._log("Real Robot restart was cancelled or could not be started.")

    def open_hardware_source(self):
        """Open the actual V10 hardware C++ source in the desktop's default editor."""
        try:
            source_path = self._find_hardware_source()
            opened = QDesktopServices.openUrl(QUrl.fromLocalFile(str(source_path)))
            if not opened:
                raise RuntimeError(
                    "The desktop could not open the source file. "
                    "Check that a default text editor is installed."
                )
            self._log(f"Opened hardware source in the default editor: {source_path}")
            self.status.setText("STATUS: HARDWARE SOURCE OPENED — EDIT KP/KD DEFAULT ARRAYS, SAVE, THEN BUILD")
        except Exception as exc:
            self._log(f"OPEN SOURCE ERROR: {exc}")
            QMessageBox.critical(self, "Open Hardware Source Failed", str(exc))

    def build_config(self):
        """Build the manually edited hardware source without rewriting its KP/KD arrays."""
        source_path = None
        source_backup = None

        answer = QMessageBox.warning(
            self, "BUILD OPENARMX HARDWARE",
            "This operation will:\n"
            "1. Locate the current v10_simple_hardware.cpp source file.\n"
            "2. Create a timestamped backup of that source file.\n"
            "3. Gracefully stop Simulation, CSV Servo Player, Back Home, Left Servo, Real Robot, Motor Manager and Motor Calibration if running.\n"
            "4. Build the existing openarmx_hardware source with colcon.\n\n"
            "IMPORTANT: The GUI will NOT edit or overwrite any KP/KD values in the C++ file.\n"
            "First use OPEN HARDWARE SOURCE, edit kp_values_ / kd_values_ manually, save the file, then build.\n\n"
            "The robot must be stationary. Keep the physical E-stop accessible.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        try:
            source_path = self._find_hardware_source()
            original_source = source_path.read_text(encoding="utf-8")
            if "kp_values_" not in original_source or "kd_values_" not in original_source:
                raise RuntimeError(
                    "The selected source does not contain both kp_values_ and kd_values_. "
                    "No build was started."
                )

            source_backup = source_path.with_name(
                source_path.name + ".backup_" + datetime.now().strftime("%Y%m%d_%H%M%S")
            )
            shutil.copy2(source_path, source_backup)
            self._log(f"Hardware source: {source_path}")
            self._log(f"Pre-build source backup: {source_backup}")

            stopped = self._stop_reconfiguration_processes()
            if stopped:
                self._log("Gracefully stopped: " + ", ".join(stopped))

            command = (
                "source /opt/ros/humble/setup.bash && "
                "colcon build --symlink-install --packages-select openarmx_hardware "
                "--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"
            )
            self.build_source_backup = source_backup
            self.build_process = start_embedded_command(
                self, command, self.WORKSPACE,
                self.build_terminal_output, "HARDWARE BUILD"
            )
            self.build_process.finished.connect(self._on_build_terminal_finished)
            self.build_process.errorOccurred.connect(self._on_build_terminal_error)
            self.build_process.start("setsid", ["bash", "-lc", command])
            self.build_button.setEnabled(False)
            self.status.setText("STATUS: COLCON BUILD RUNNING — SEE INTEGRATED BUILD TERMINAL")
            self._log("Colcon build started in the integrated terminal.")
            return
        except Exception as exc:
            self.status.setText("STATUS: HARDWARE BUILD FAILED — CHECK LOG")
            self._log(f"BUILD ERROR: {exc}")
            QMessageBox.critical(self, "Hardware Build Failed", str(exc))





# ============================================================
# MAIN WINDOW
# ============================================================

class MainWindow(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("OPENARMX ROBOT CONTROL STATION")
        # Explicitly request all standard window controls from the desktop
        # window manager, including the maximize/restore button.
        self.setWindowFlags(
            Qt.WindowType.Window
            | Qt.WindowType.WindowMinimizeButtonHint
            | Qt.WindowType.WindowMaximizeButtonHint
            | Qt.WindowType.WindowCloseButtonHint
        )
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
        self.robot_control_page = RobotControlPage()
        self.parameters_page = ParametersPage(
            robot_control_page=self.robot_control_page,
            device_page=self.device_page,
        )
        self.tabs.addTab(self.device_page, "01  DEVICE CONNECTION")
        self.tabs.addTab(self.robot_control_page, "02  ROBOT CONTROL")
        self.robot_status_page = RobotStatusPage(self.robot_control_page)
        self.robot_control_page.on_status_requested = (
            lambda: self.tabs.setCurrentWidget(self.robot_status_page)
        )
        self.robot_control_page.on_csv_started = (
            self.robot_status_page.begin_player_session
        )
        self.tabs.addTab(self.robot_status_page, "03  ROBOT STATUS")
        self.tabs.addTab(self.parameters_page, "04  PARAMETERS")

        main.addWidget(self.tabs, 1)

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

    def write_log(self, message):
        print(f"[CONTROL STATION] {message}", flush=True)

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

    def closeEvent(self, event):
        robot_jobs = (
            self.robot_control_page.active_process_names()
            if hasattr(self, "robot_control_page") else []
        )
        device_jobs = []
        if hasattr(self, "device_page"):
            device = self.device_page
            if (
                (device.can_process is not None and device.can_process.state() != QProcess.ProcessState.NotRunning)
                or read_terminal_wrapper_pid(device.can_pid_file) is not None
            ):
                device_jobs.append("CAN SETUP")
            if (
                (device.motor_process is not None and device.motor_process.state() != QProcess.ProcessState.NotRunning)
                or read_terminal_wrapper_pid(device.motor_pid_file) is not None
            ):
                device_jobs.append("MOTOR CALIBRATION")
            if (
                (device.motor_manager_process is not None and device.motor_manager_process.state() != QProcess.ProcessState.NotRunning)
                or read_terminal_wrapper_pid(device.motor_manager_pid_file) is not None
            ):
                device_jobs.append("MOTOR MANAGER")

        parameter_jobs = (
            self.parameters_page.active_process_names()
            if hasattr(self, "parameters_page") else []
        )
        active = robot_jobs + device_jobs + parameter_jobs
        if active:
            answer = QMessageBox.warning(
                self,
                "SHUT DOWN OPENARMX CONTROL STATION",
                "Closing the Control Station will stop all jobs launched by this application, "
                "including their ROS 2 process groups and embedded terminal sessions.\n\n"
                "Active jobs:\n• " + "\n• ".join(active) +
                "\n\nContinue with complete shutdown?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if answer != QMessageBox.StandardButton.Yes:
                event.ignore()
                return

        # Keep the GUI visible while application-managed processes stop.
        progress = QProgressDialog(
            "Preparing safe shutdown...", "Please wait", 0, 5, self
        )
        progress.setWindowTitle("OPENARMX CONTROL STATION SHUTDOWN")
        progress.setWindowModality(Qt.WindowModality.ApplicationModal)
        progress.setCancelButton(None)
        progress.setMinimumDuration(0)
        progress.setValue(0)
        progress.show()
        QApplication.processEvents()

        def shutdown_step(value, message):
            progress.setLabelText(message)
            progress.setValue(value)
            QApplication.processEvents()

        try:
            shutdown_step(1, "1/5  Stopping CSV player, MoveIt, Servo and simulation...")
            if hasattr(self, "robot_control_page"):
                self.robot_control_page.shutdown_all(graceful_timeout=15.0)

            shutdown_step(2, "2/5  Stopping CAN setup, motor manager and calibration...")
            if hasattr(self, "device_page"):
                self.device_page.shutdown_all()

            shutdown_step(3, "3/5  Stopping ROS telemetry subscriber...")
            if hasattr(self, "robot_status_page"):
                self.robot_status_page.shutdown()

            shutdown_step(4, "4/5  Stopping parameter/build processes...")
            if hasattr(self, "parameters_page"):
                self.parameters_page.shutdown_all()

            shutdown_step(5, "5/5  Stopping ROS 2 CLI daemon...")
            ros2_cli = shutil.which("ros2")
            if ros2_cli:
                try:
                    result = subprocess.run(
                        [ros2_cli, "daemon", "stop"],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        timeout=8,
                        check=False,
                    )
                    self.write_log(
                        "ROS 2 CLI daemon stopped."
                        if result.returncode == 0
                        else f"ROS 2 CLI daemon stop returned {result.returncode}: {result.stdout.strip()}"
                    )
                except (OSError, subprocess.TimeoutExpired) as exc:
                    self.write_log(f"ROS 2 CLI daemon stop warning: {exc}")

            progress.setLabelText("Shutdown complete. Closing Control Station...")
            progress.setValue(5)
            QApplication.processEvents()
        except Exception as exc:
            progress.close()
            QMessageBox.critical(
                self, "SHUTDOWN INCOMPLETE",
                "A shutdown step failed. The Control Station will remain open so you can inspect the issue.\n\n"
                f"{exc}"
            )
            event.ignore()
            return

        progress.close()
        event.accept()


# ============================================================
# APPLICATION ENTRY
# ============================================================

def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)

    # Startup policy: stop all ROS 2/RViz processes owned by this user,
    # including processes launched from other terminals/projects, and stop
    # the ROS 2 CLI daemon before creating the Control Station window.
    cleanup_ok, cleanup_details = cleanup_all_ros_rviz_processes()
    if cleanup_details:
        print("[STARTUP ROS CLEANUP] " + " | ".join(cleanup_details), flush=True)
    if not cleanup_ok:
        QMessageBox.critical(
            None,
            "CONTROL STATION ROS CLEANUP FAILED",
            "ROS/RViz cleanup could not "
            "be fully stopped. The application will not start another ROS session.\n\n"
            + "\n".join(cleanup_details)
        )
        return

    window = MainWindow()
    window.show()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()

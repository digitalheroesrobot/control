"""Shared widgets, styling, imports, and process-management utilities."""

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

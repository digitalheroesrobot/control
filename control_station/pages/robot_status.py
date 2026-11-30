"""Robot telemetry, joint limits, and fault-history page."""

from ..common import (
    csv,
    json,
    math,
    os,
    queue,
    time,
    signal,
    subprocess,
    threading,
    datetime,
    Path,
    QScrollArea,
    Qt,
    QTimer,
    QProcess,
    QColor,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QFrame,
    QLabel,
    QPushButton,
    QPlainTextEdit,
    QMessageBox,
    QFileDialog,
    QProgressBar,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QAbstractItemView,
    QDialog,
    COLORS,
    HUDPanel,
)
from PySide6.QtWidgets import QSplitter, QToolButton, QGridLayout
from .robot_control import PlayerConfigDialog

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
    # Configuration schema is derived from the editor metadata.
    # Actual values are loaded only from openarmx_csv_servo_player_config.json.
    PLAYER_CONFIG_KEYS = frozenset(
        key for key, *_ in PlayerConfigDialog.SCALAR_FIELDS
    ) | {"limit_detour_distances", "joint_limits"}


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
        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.setChildrenCollapsible(False)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)
        scroll.setWidget(content)
        splitter.addWidget(scroll)

        self.config_sidebar = QWidget()
        self.config_sidebar.setMinimumWidth(260)
        self.config_sidebar.setMaximumWidth(390)
        sidebar_layout = QVBoxLayout(self.config_sidebar)
        sidebar_layout.setContentsMargins(8, 12, 8, 12)
        sidebar_layout.setSpacing(10)
        config_panel = HUDPanel("ACTIVE PLAYER SETTINGS")
        self.config_source_label = QLabel("● SAVED CONFIGURATION  /  PLAYER STATUS UNKNOWN")
        self.config_source_label.setObjectName("HealthUnknown")
        self.config_source_label.setWordWrap(True)
        config_panel.add_widget(self.config_source_label)

        metric_grid = QGridLayout()
        metric_grid.setContentsMargins(0, 4, 0, 4)
        metric_grid.setHorizontalSpacing(6)
        metric_grid.setVerticalSpacing(7)
        self.config_metric_labels = {}
        # Only the five operator-requested settings are displayed.
        metric_specs = [
            ("joint_limit_margin", "🛡", "JOINT LIMIT MARGIN", "rad", 3),
            ("position_tolerance", "🎯", "POSITION TOLERANCE", "m", 3),
            ("orientation_tolerance", "🧭", "ORIENTATION TOLERANCE", "rad", 3),
            ("servo_rate", "⏱", "SERVO UPDATE RATE", "Hz", 0),
        ]
        for index, (key, icon, title, unit, digits) in enumerate(metric_specs):
            card = QFrame()
            card.setObjectName("SubPanel")
            card_layout = QHBoxLayout(card)
            card_layout.setContentsMargins(9, 7, 9, 7)
            card_layout.setSpacing(8)
            icon_label = QLabel(icon)
            icon_label.setMinimumWidth(28)
            icon_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            icon_label.setStyleSheet("font-size: 20px;")
            text_layout = QVBoxLayout()
            text_layout.setContentsMargins(0, 0, 0, 0)
            text_layout.setSpacing(1)
            title_label = QLabel(title)
            title_label.setObjectName("Dim")
            title_label.setWordWrap(True)
            value_label = QLabel("--")
            value_label.setObjectName("Value")
            value_label.setWordWrap(True)
            unit_label = QLabel(unit)
            unit_label.setObjectName("Dim")
            text_layout.addWidget(title_label)
            text_layout.addWidget(value_label)
            text_layout.addWidget(unit_label)
            card_layout.addWidget(icon_label)
            card_layout.addLayout(text_layout, 1)
            metric_grid.addWidget(card, index, 0)
            self.config_metric_labels[key] = (value_label, digits)

        config_panel.add_layout(metric_grid)

        limits_card = QFrame()
        limits_card.setObjectName("SubPanel")
        limits_layout = QVBoxLayout(limits_card)
        limits_layout.setContentsMargins(9, 8, 9, 8)
        limits_layout.setSpacing(5)
        limits_heading = QHBoxLayout()
        limits_icon = QLabel("↔")
        limits_icon.setStyleSheet("font-size: 20px;")
        limits_title = QLabel("JOINT POSITION LIMITS")
        limits_title.setObjectName("Section")
        limits_heading.addWidget(limits_icon)
        limits_heading.addWidget(limits_title, 1)
        limits_layout.addLayout(limits_heading)
        limits_unit = QLabel("LEFT ARM  ·  RADIANS")
        limits_unit.setObjectName("Dim")
        limits_layout.addWidget(limits_unit)
        self.config_joint_limit_labels = {}
        limits_grid = QGridLayout()
        limits_grid.setContentsMargins(0, 0, 0, 0)
        limits_grid.setHorizontalSpacing(5)
        limits_grid.setVerticalSpacing(4)
        for row in range(7):
            joint_label = QLabel(f"J{row + 1}")
            joint_label.setObjectName("Dim")
            range_label = QLabel("--  TO  --")
            range_label.setObjectName("Value")
            range_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            limits_grid.addWidget(joint_label, row, 0)
            limits_grid.addWidget(range_label, row, 1)
            self.config_joint_limit_labels[f"openarmx_left_joint{row + 1}"] = range_label
        limits_layout.addLayout(limits_grid)
        config_panel.add_widget(limits_card)

        config_scroll = QScrollArea()
        config_scroll.setWidgetResizable(True)
        config_scroll.setFrameShape(QFrame.Shape.NoFrame)
        config_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        config_scroll.setWidget(config_panel)
        sidebar_layout.addWidget(config_scroll, 1)
        sidebar_layout.addStretch(0)
        splitter.addWidget(self.config_sidebar)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 0)
        splitter.setSizes([1000, 320])
        heading_row = QHBoxLayout()
        heading = QLabel("ROBOT STATUS  /  CSV SERVO LIVE MONITOR")
        heading.setObjectName("Section")
        heading_row.addWidget(heading, 1)
        self.config_sidebar_toggle = QToolButton()
        self.config_sidebar_toggle.setText("CSV CONFIG  ◀")
        self.config_sidebar_toggle.setCheckable(True)
        self.config_sidebar_toggle.setChecked(True)
        self.config_sidebar_toggle.setToolTip("Expand or fold the CSV Servo Player configuration sidebar.")
        self.config_sidebar_toggle.clicked.connect(self._toggle_config_sidebar)
        heading_row.addWidget(self.config_sidebar_toggle)
        self.config_button = QPushButton("EDIT PLAYER CONFIG")
        self.config_button.setMinimumHeight(34)
        self.config_button.clicked.connect(self.edit_player_config)
        self.config_button.setToolTip("Edit the JSON configuration file.")
        heading_row.addWidget(self.config_button)
        outer.addLayout(heading_row)
        outer.addWidget(splitter)

        telemetry_row = QHBoxLayout()
        self.telemetry_status = QLabel("PLAYER TELEMETRY: WAITING")
        self.telemetry_status.setObjectName("Value")
        telemetry_row.addWidget(self.telemetry_status, 1)
        self.stage_label = QLabel("STAGE: --")
        self.stage_label.setObjectName("Dim")
        telemetry_row.addWidget(self.stage_label)
        layout.addLayout(telemetry_row)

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

        phase_panel = HUDPanel("WAYPOINT EXECUTION PHASES  |  PLAN AND ROBOT MOTION ARE SEPARATE")
        phase_row = QHBoxLayout()
        self.plan_phase_card = QFrame()
        self.plan_phase_card.setObjectName("SubPanel")
        plan_layout = QVBoxLayout(self.plan_phase_card)
        self.plan_phase_title = QLabel("1  PLAN / MOTION PLANNING")
        self.plan_phase_title.setObjectName("Section")
        self.plan_phase_state = QLabel("WAITING FOR WAYPOINT")
        self.plan_phase_state.setObjectName("HealthUnknown")
        self.plan_phase_state.setWordWrap(True)
        plan_layout.addWidget(self.plan_phase_title)
        plan_layout.addWidget(self.plan_phase_state)
        self.robot_phase_card = QFrame()
        self.robot_phase_card.setObjectName("SubPanel")
        robot_layout = QVBoxLayout(self.robot_phase_card)
        self.robot_phase_title = QLabel("2  REAL ROBOT / SERVO EXECUTION")
        self.robot_phase_title.setObjectName("Section")
        self.robot_phase_state = QLabel("WAITING — NO MOTION")
        self.robot_phase_state.setObjectName("HealthUnknown")
        self.robot_phase_state.setWordWrap(True)
        robot_layout.addWidget(self.robot_phase_title)
        robot_layout.addWidget(self.robot_phase_state)
        phase_row.addWidget(self.plan_phase_card, 1)
        phase_row.addWidget(self.robot_phase_card, 1)
        phase_panel.add_layout(phase_row)
        layout.addWidget(phase_panel)

        timing_panel = HUDPanel("TIME SYNCHRONIZATION AUDIT  |  ALL TIMES IN SECONDS")
        self.timing_text = QPlainTextEdit()
        self.timing_text.setReadOnly(True)
        self.timing_text.setMaximumHeight(125)
        self.timing_text.setPlaceholderText(
            "Waiting for JointState stamp, trajectory desired time, and TF timestamp."
        )
        timing_panel.add_widget(self.timing_text)
        layout.addWidget(timing_panel)

        diagnosis_panel = HUDPanel("STOP REASON / ROOT-CAUSE DIAGNOSIS")
        self.diagnosis_banner = QLabel("WAITING FOR EXECUTION DIAGNOSTICS")
        self.diagnosis_banner.setObjectName("HealthUnknown")
        self.diagnosis_banner.setWordWrap(True)
        self.diagnosis_banner.setMinimumHeight(54)
        self.diagnosis_banner.setAlignment(Qt.AlignmentFlag.AlignVCenter)
        self.diagnosis_details = QPlainTextEdit()
        self.diagnosis_details.setReadOnly(True)
        self.diagnosis_details.setMaximumHeight(190)
        self.diagnosis_details.setPlaceholderText(
            "The page will identify whether execution stopped because of a "
            "joint-limit rejection, TCP tolerance failure, or another reported error."
        )
        diagnosis_panel.add_widget(self.diagnosis_banner)
        diagnosis_panel.add_widget(self.diagnosis_details)
        layout.addWidget(diagnosis_panel)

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

        analysis_panel = HUDPanel(
            "SYNCHRONIZED TELEMETRY / OBSERVATION-ONLY  |  CONTROL PATH ISOLATED"
        )
        self.analysis_text = QPlainTextEdit()
        self.analysis_text.setReadOnly(True)
        self.analysis_text.setMaximumHeight(180)
        self.analysis_text.setPlaceholderText(
            "Waiting for synchronized telemetry analysis..."
        )
        analysis_panel.add_widget(self.analysis_text)
        layout.addWidget(analysis_panel)
        self._set_health_state("UNKNOWN", [
            "Robot telemetry has not arrived yet. Start the CSV player to enable live diagnostics."
        ])



        live_grid = QGridLayout()
        live_grid.setSpacing(10)

        joint_panel = HUDPanel(
            "LEFT ARM JOINT FEEDBACK / RAD  |  SAFE RANGE INCLUDES CONFIGURED MARGIN"
        )
        self.joint_table = QTableWidget(7, 11)
        self.joint_table.setHorizontalHeaderLabels(
            ["JOINT", "DESIRED(t) / rad", "ACTUAL / rad",
             "TRACKING ERROR / rad", "GOAL ERROR / rad",
             "SAFE RANGE / rad", "PHYSICAL RANGE / rad",
             "DESIRED STAMP / s", "JOINTSTATE STAMP / s",
             "SYNC Δt / s", "FEEDBACK AGE / s"]
        )
        self._configure_table(self.joint_table)
        self.joint_table.setMinimumHeight(300)
        self.joint_table.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.joint_table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.joint_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.ResizeToContents
        )
        for column in range(7, 11):
            self.joint_table.setColumnWidth(column, 125)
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
            for col in range(1, 11):
                self.joint_table.setItem(row, col, QTableWidgetItem("--"))
        joint_panel.add_widget(self.joint_table)
        joint_time_legend = QLabel(
            "TIME COLUMNS: DESIRED STAMP = trajectory sample time  |  "
            "JOINTSTATE STAMP = sensor_msgs/JointState.header.stamp  |  "
            "SYNC Δt = JOINTSTATE − DESIRED (positive = newer feedback)  |  "
            "FEEDBACK AGE = sample age"
        )
        joint_time_legend.setObjectName("Dim")
        joint_time_legend.setWordWrap(True)
        joint_panel.add_widget(joint_time_legend)
        joint_panel.add_widget(self.joint_feedback_source_label)
        live_grid.addWidget(joint_panel, 0, 0)

        tcp_panel = HUDPanel("WAYPOINT -- / --")
        self.tcp_panel = tcp_panel
        self.tcp_table = QTableWidget(7, 4)
        self.tcp_table.setHorizontalHeaderLabels(["POSITION", "TARGET", "ACTUAL", "ERROR"])
        self._configure_table(self.tcp_table)
        for row, field in enumerate(self.POSE_FIELDS):
            display_field = f"{field} (m)" if row < 3 else field
            self.tcp_table.setItem(row, 0, QTableWidgetItem(display_field))
            for col in range(1, 4):
                self.tcp_table.setItem(row, col, QTableWidgetItem("--"))
        tcp_panel.add_widget(self.tcp_table)
        self.tcp_error_summary = QLabel("POSITION ERROR: -- m  |  ORIENTATION ERROR: -- rad")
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
            "Linear X (m/s)", "Linear Y (m/s)", "Linear Z (m/s)",
            "Angular X (rad/s)", "Angular Y (rad/s)", "Angular Z (rad/s)"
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

        self.waypoint_table = QTableWidget(0, 14)
        self.waypoint_table.setHorizontalHeaderLabels(
            ["#", "GROUP", "CSV t / s", "x / m", "y / m", "z / m",
             "qx", "qy", "qz", "qw", "DESIRED STAMP / s",
             "JOINTSTATE STAMP / s", "SYNC Δt / s", "FEEDBACK AGE / s"]
        )
        self._configure_table(self.waypoint_table)
        self.waypoint_table.setMinimumHeight(340)
        self.waypoint_table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.waypoint_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.ResizeToContents
        )
        for column in range(10, 14):
            self.waypoint_table.setColumnWidth(column, 135)
        self.waypoint_table.setVerticalScrollMode(
            QAbstractItemView.ScrollMode.ScrollPerItem
        )
        # Keep CSV rows visually uniform; current-waypoint selection is styled separately.
        self.waypoint_table.setAlternatingRowColors(False)
        csv_panel.add_widget(self.waypoint_table)
        self.waypoint_time_legend = QLabel(
            "The highlighted waypoint row shows its live DESIRED(t) stamp, "
            "JointState feedback stamp, signed synchronization delta, and feedback age. "
            "Other waypoint rows are planned CSV data only."
        )
        self.waypoint_time_legend.setObjectName("Dim")
        self.waypoint_time_legend.setWordWrap(True)
        csv_panel.add_widget(self.waypoint_time_legend)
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
            self.config_source_label.setText(f"LOCAL CONFIG ERROR: {exc}")
            self.config_source_label.setStyleSheet(f"color: {COLORS['red']};")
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
        required = cls.PLAYER_CONFIG_KEYS
        if not isinstance(config, dict) or set(config) != required:
            present = set(config) if isinstance(config, dict) else set()
            missing = sorted(required - present)
            extra = sorted(present - required)
            raise ValueError(
                "Configuration keys do not match the CSV Servo Player schema. "
                f"Missing={missing}; Extra={extra}"
            )
        normalized = dict(config)
        positive = (
            "position_tolerance", "orientation_tolerance", "servo_rate",
            "max_linear_speed", "max_angular_speed", "cartesian_max_step",
            "cartesian_min_fraction", "max_csv_jump", "max_correction_time",
            "max_linear_acceleration", "max_angular_acceleration",
            "servo_log_period", "command_tf_cache_period", "max_feedback_age",
        )
        nonnegative = (
            "joint_limit_margin", "servo_linear_gain", "servo_angular_gain"
        )
        for key in positive + nonnegative:
            value = float(config[key])
            if not math.isfinite(value) or (
                value <= 0.0 if key in positive else value < 0.0
            ):
                raise ValueError(f"{key} has an invalid value: {value}")
            normalized[key] = value
        if not (0.0 < normalized["cartesian_min_fraction"] <= 1.0):
            raise ValueError("cartesian_min_fraction must be > 0 and <= 1")
        attempts = int(config["limit_replan_attempts"])
        if attempts < 1 or attempts > 500:
            raise ValueError("limit_replan_attempts must be between 1 and 500")
        normalized["limit_replan_attempts"] = attempts

        detours = config["limit_detour_distances"]
        if not isinstance(detours, (list, tuple)) or not detours:
            raise ValueError("limit_detour_distances must be a non-empty list")
        normalized["limit_detour_distances"] = [
            float(value) for value in detours
        ]
        if not all(math.isfinite(value) for value in normalized["limit_detour_distances"]):
            raise ValueError("limit_detour_distances must contain finite numbers")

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
            raise FileNotFoundError(
                f"Required player configuration file not found: {self.config_path}"
            )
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
                "" if same_path else
                "Player is loading a different config file. Editing is disabled to avoid changing the wrong file."
            )
        elif not runtime:
            self.config_button.setEnabled(True)

        try:
            saved = self._read_player_config()
        except Exception as exc:
            self.config_source_label.setText("✖ CONFIG FILE ERROR")
            self.config_source_label.setStyleSheet(
                f"color: {COLORS['red']}; font-weight: bold;"
            )
            for label, _digits in self.config_metric_labels.values():
                label.setText("--")
            for label in self.config_joint_limit_labels.values():
                label.setText("--")
            return

        required = tuple(self.config_metric_labels.keys()) + ("joint_limits",)
        matches = False
        if isinstance(config, dict) and all(key in config for key in required):
            try:
                matches = all(
                    math.isclose(float(config[key]), float(saved[key]), rel_tol=0.0, abs_tol=1e-9)
                    for key in self.config_metric_labels
                )
                for joint_name in self.config_joint_limit_labels:
                    live_bounds = config["joint_limits"].get(joint_name)
                    saved_bounds = saved["joint_limits"].get(joint_name)
                    if not isinstance(live_bounds, (list, tuple)) or len(live_bounds) != 2:
                        matches = False
                        break
                    if not isinstance(saved_bounds, (list, tuple)) or len(saved_bounds) != 2:
                        matches = False
                        break
                    if not all(
                        math.isclose(float(a), float(b), rel_tol=0.0, abs_tol=1e-9)
                        for a, b in zip(live_bounds, saved_bounds)
                    ):
                        matches = False
                        break
            except (TypeError, ValueError, OverflowError, AttributeError):
                matches = False

        # The HUD always renders the values read back from the JSON file.
        # It labels them as applied only when the running Player reports an
        # exact numeric match for all four scalar settings and all seven limits.
        for key, (label, digits) in self.config_metric_labels.items():
            value = saved[key]
            label.setText(f"{float(value):.{digits}f}")
        for joint_name, label in self.config_joint_limit_labels.items():
            low, high = saved["joint_limits"][joint_name]
            label.setText(f"{float(low):.3f}  —  {float(high):.3f}")

        if runtime and matches:
            self.config_source_label.setText("✓ APPLIED  =  SAVED JSON")
            self.config_source_label.setStyleSheet(
                f"color: {COLORS['green']}; font-weight: bold;"
            )
        elif runtime:
            self.config_source_label.setText("⚠ PLAYER CONFIG ≠ SAVED JSON")
            self.config_source_label.setStyleSheet(
                f"color: {COLORS['red']}; font-weight: bold;"
            )
        else:
            self.config_source_label.setText("● SAVED JSON  ·  WAITING FOR PLAYER CONFIRMATION")
            self.config_source_label.setStyleSheet(
                f"color: {COLORS['yellow']}; font-weight: bold;"
            )

    def _toggle_config_sidebar(self, expanded):
        self.config_sidebar.setVisible(bool(expanded))
        self.config_sidebar_toggle.setText(
            "CSV CONFIG  ◀" if expanded else "CSV CONFIG  ▶"
        )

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

    @staticmethod
    def _diagnostic_number(value, unit):
        try:
            number = float(value)
            if not math.isfinite(number):
                return "--"
            return f"{number:.3f} {unit}"
        except (TypeError, ValueError):
            return "--"

    def _update_stop_diagnosis(self, data):
        """Present the strongest evidence for why playback stopped.

        This is observation-only. It never sends commands or changes thresholds.
        A measured deviation is not labelled as the stop cause unless the player
        reported a matching failure or the telemetry proves a limit violation.
        """
        fault = data.get("fault") if isinstance(data.get("fault"), dict) else {}
        fault_type = str(fault.get("type") or "")
        fault_message = str(
            fault.get("message") or data.get("last_error") or ""
        )
        last_error = str(data.get("last_error") or "")
        stage = str(data.get("stage") or "UNKNOWN").upper()
        config = data.get("config") if isinstance(data.get("config"), dict) else {}
        states = data.get("joint_limit_state") or {}
        tracking = data.get("joint_tracking_error_rad") or {}
        goal_error = data.get("joint_goal_error_rad") or {}

        position_error = data.get("position_error_m")
        orientation_error = data.get("orientation_error_rad")
        position_tolerance = data.get(
            "position_tolerance_m", config.get("position_tolerance")
        )
        orientation_tolerance = data.get(
            "orientation_tolerance_rad", config.get("orientation_tolerance")
        )

        evidence = []
        severity = "UNKNOWN"
        headline = "CAUSE NOT CONFIRMED — MORE EXECUTION EVIDENCE REQUIRED"

        # 1. Explicit trajectory preflight rejection is definitive.
        if fault_type == "JOINT_LIMIT_MARGIN" or "JOINT_LIMIT" in stage:
            severity = "CRITICAL"
            headline = "STOP CAUSE: PLANNED TRAJECTORY VIOLATED JOINT LIMIT"
            evidence.append("CONFIRMED BY PLAYER: trajectory rejected by joint_limit_margin.")
            for item in fault.get("joints") or []:
                evidence.append(
                    f"{item.get('joint', 'UNKNOWN')}: planned "
                    f"[{self._diagnostic_number(item.get('trajectory_min_rad'), 'rad')}, "
                    f"{self._diagnostic_number(item.get('trajectory_max_rad'), 'rad')}]; "
                    f"allowed [{self._diagnostic_number(item.get('allowed_lower_rad'), 'rad')}, "
                    f"{self._diagnostic_number(item.get('allowed_upper_rad'), 'rad')}]; "
                    f"excess low/high "
                    f"{self._diagnostic_number(item.get('lower_excess_rad'), 'rad')} / "
                    f"{self._diagnostic_number(item.get('upper_excess_rad'), 'rad')}."
                )

        # 2. A measured physical-limit violation is independent evidence.
        physical_violations = []
        planned_violations = []
        for name in self.JOINT_NAMES:
            state = states.get(name) or {}
            actual = state.get("actual_rad")
            physical_low, physical_high = (
                state.get("physical_lower_rad"), state.get("physical_upper_rad")
            )
            safe_low, safe_high = state.get("safe_lower_rad"), state.get("safe_upper_rad")
            minimum, maximum = (
                state.get("trajectory_min_rad"), state.get("trajectory_max_rad")
            )
            if actual is not None and physical_low is not None and physical_high is not None:
                if float(actual) < float(physical_low) or float(actual) > float(physical_high):
                    physical_violations.append(
                        f"{name}: actual {self._diagnostic_number(actual, 'rad')} "
                        f"outside physical [{self._diagnostic_number(physical_low, 'rad')}, "
                        f"{self._diagnostic_number(physical_high, 'rad')}]."
                    )
            if safe_low is not None and safe_high is not None:
                if (
                    (minimum is not None and float(minimum) < float(safe_low))
                    or (maximum is not None and float(maximum) > float(safe_high))
                ):
                    planned_violations.append(
                        f"{name}: planned range "
                        f"[{self._diagnostic_number(minimum, 'rad')}, "
                        f"{self._diagnostic_number(maximum, 'rad')}] outside safe "
                        f"[{self._diagnostic_number(safe_low, 'rad')}, "
                        f"{self._diagnostic_number(safe_high, 'rad')}]."
                    )

        if physical_violations:
            severity = "CRITICAL"
            headline = "ACTUAL JOINT POSITION OUTSIDE PHYSICAL LIMIT"
            evidence.extend(physical_violations)
        elif planned_violations and not fault_type == "JOINT_LIMIT_MARGIN":
            if severity != "CRITICAL":
                severity = "CRITICAL"
                headline = "PLANNED PATH EXCEEDS CONFIGURED SAFE JOINT RANGE"
            evidence.extend(planned_violations)

        # 3. Distinguish the known TCP final verification exception.
        tcp_failure = (
            "waypoint final tolerance verification failed" in last_error.lower()
            or "servo failed to reach waypoint tolerance" in last_error.lower()
            or "tolerance" in fault_message.lower()
            and ("waypoint" in fault_message.lower() or "tcp" in fault_message.lower())
        )
        if tcp_failure:
            severity = "CRITICAL"
            headline = "STOP CAUSE: TCP POSITION / ORIENTATION TOLERANCE FAILED"
            evidence.append(f"PLAYER REPORTED: {last_error or fault_message}")
            evidence.append(
                f"TCP position error: {self._diagnostic_number(position_error, 'm')} "
                f"(limit {self._diagnostic_number(position_tolerance, 'm')}); "
                f"orientation error: {self._diagnostic_number(orientation_error, 'rad')} "
                f"(limit {self._diagnostic_number(orientation_tolerance, 'rad')})."
            )

        # 4. Always show the largest time-aligned joint deviation, but do not
        # invent a joint stopping tolerance that is not present in the config.
        deviations = []
        for name in self.JOINT_NAMES:
            value = tracking.get(name)
            if value is not None:
                try:
                    deviations.append((abs(float(value)), name, float(value)))
                except (TypeError, ValueError):
                    pass
        if deviations:
            magnitude, name, signed = max(deviations)
            direction = (
                "ACTUAL IS AHEAD / OVERSHOOT"
                if signed < 0.0 else "ACTUAL IS BEHIND / LAG"
                if signed > 0.0 else "MATCHED"
            )
            evidence.append(
                f"LARGEST TIME-ALIGNED JOINT ERROR (DESIRED(t) - ACTUAL): "
                f"{name} = {signed:+.3f} rad; {direction}. "
                "This is measured deviation, not proof of the stop trigger."
            )

        goal_deviations = []
        for name in self.JOINT_NAMES:
            value = goal_error.get(name)
            if value is not None:
                try:
                    goal_deviations.append((abs(float(value)), name, float(value)))
                except (TypeError, ValueError):
                    pass
        if goal_deviations:
            _, name, value = max(goal_deviations)
            evidence.append(
                f"LARGEST FINAL GOAL ERROR (GOAL - ACTUAL): "
                f"{name} = {value:+.3f} rad."
            )

        # If no specific cause is confirmed, preserve the actual exception
        # instead of guessing from a nonzero Servo status or a tracking error.
        if severity == "UNKNOWN" and (last_error or fault_type or "ERROR" in stage):
            severity = "CRITICAL"
            headline = "EXECUTION STOPPED — ROOT CAUSE NOT CLASSIFIED"
            if fault_type:
                evidence.append(f"FAILURE TYPE: {fault_type}")
            if last_error or fault_message:
                evidence.append(f"PLAYER ERROR: {last_error or fault_message}")
            evidence.append(
                "No confirmed joint-limit or TCP-tolerance trigger was found in the received telemetry."
            )
            if data.get("servo_status") is not None and int(data.get("servo_status")) != 0:
                evidence.append(
                    f"MoveIt Servo reported non-zero status {data.get('servo_status')}; "
                    "this is a fault indicator, not sufficient by itself to identify the stop cause."
                )

        if severity == "UNKNOWN" and not (last_error or fault_type or "ERROR" in stage):
            if stage in ("WAYPOINT_COMPLETE", "COMPLETED", "DONE"):
                severity = "OK"
                headline = "NO STOP FAULT REPORTED — EXECUTION COMPLETED"
                evidence.append("The player reports a completed waypoint and no active fault.")
            elif stage in ("PLANNING", "MOVEIT_EXECUTION", "SERVO_CORRECTION"):
                severity = "WARNING"
                headline = "EXECUTION ACTIVE — MONITORING FOR DEVIATION"
                evidence.append(f"Current player stage: {stage}.")
            else:
                evidence.append(f"Current player stage: {stage}; waiting for a definitive stop reason.")

        evidence.insert(
            0,
            f"PLAYER STAGE: {stage}; SERVO STATUS: "
            f"{data.get('servo_status') if data.get('servo_status') is not None else 'NOT RECEIVED'}."
        )

        styles = {
            "CRITICAL": "HealthCritical",
            "WARNING": "HealthWarning",
            "OK": "HealthOK",
            "UNKNOWN": "HealthUnknown",
        }
        self.diagnosis_banner.setObjectName(styles.get(severity, "HealthUnknown"))
        self.diagnosis_banner.setText(headline)
        self.diagnosis_banner.style().unpolish(self.diagnosis_banner)
        self.diagnosis_banner.style().polish(self.diagnosis_banner)
        self.diagnosis_details.setPlainText("\\n".join(evidence))

    @staticmethod
    def _set_phase_label(label, text, state):
        style = {"active": "HealthWarning", "passed": "HealthOK",
                 "failed": "HealthCritical", "idle": "HealthUnknown"}.get(state, "HealthUnknown")
        label.setObjectName(style)
        label.setText(text)
        label.style().unpolish(label)
        label.style().polish(label)

    def _update_execution_phases(self, data):
        stage = str(data.get("stage") or "UNKNOWN").upper()
        active = bool(data.get("trajectory_execution_active"))
        fault = data.get("fault") if isinstance(data.get("fault"), dict) else {}
        fault_type = str(fault.get("type") or "").upper()
        last_error = str(data.get("last_error") or "").lower()
        dry_run = not bool(data.get("execute_enabled"))

        plan_state, plan_text = "idle", "WAITING FOR WAYPOINT"
        robot_state, robot_text = "idle", "WAITING — NO ROBOT MOTION"
        if stage == "PLANNING":
            plan_state, plan_text = "active", "PLAN IN PROGRESS — MOVEIT COMPUTING PATH"
        elif stage in {"MOVEIT_EXECUTION", "MOVEIT_EXECUTION_COMPLETE",
                       "SERVO_CORRECTION", "SERVO_CORRECTION_COMPLETE",
                       "WAYPOINT_COMPLETE", "PLAYBACK_PROGRESS", "PLAYBACK_FINISHED",
                       "DRY_RUN_WAYPOINT_PLANNED"}:
            plan_state, plan_text = "passed", "PLAN PASSED — TRAJECTORY ACCEPTED"

        if stage == "MOVEIT_EXECUTION":
            robot_state, robot_text = (
                ("active", "ROBOT MOVING — MOVEIT TRAJECTORY EXECUTION")
                if active else
                ("active", "PLAN PASSED — WAITING FOR MOVEIT EXECUTION START")
            )
        elif stage == "MOVEIT_EXECUTION_COMPLETE":
            robot_state, robot_text = "active", "MOVEIT COMPLETE — TCP SERVO CORRECTION NEXT"
        elif stage == "SERVO_CORRECTION":
            robot_state, robot_text = "active", "ROBOT MOVING — TCP SERVO CORRECTION"
        elif stage == "SERVO_CORRECTION_COMPLETE":
            robot_state, robot_text = "active", "SERVO COMPLETE — VERIFYING WAYPOINT"
        elif stage in {"WAYPOINT_COMPLETE", "PLAYBACK_PROGRESS", "PLAYBACK_FINISHED"}:
            robot_state, robot_text = "passed", "WAYPOINT COMPLETE — TARGET VERIFICATION PASSED"
        elif stage == "DRY_RUN_WAYPOINT_PLANNED":
            robot_state, robot_text = "idle", "DRY RUN — PLAN ONLY; NO ROBOT MOTION"

        is_error = stage.startswith("ERROR") or bool(last_error) or bool(fault)
        if is_error:
            if fault_type in {"JOINT_LIMIT_MARGIN", "PLAN_INVALID"}:
                plan_state, plan_text = "failed", f"PLAN REJECTED — {fault_type}"
                robot_state, robot_text = "idle", "ROBOT MOTION NOT STARTED FOR THIS WAYPOINT"
            elif "tolerance" in last_error or "servo" in last_error:
                plan_state, plan_text = "passed", "PLAN PASSED — MOVEIT PATH ACCEPTED"
                robot_state, robot_text = "failed", "ROBOT EXECUTION / TCP SERVO TOLERANCE FAILED"
            else:
                plan_state, plan_text = "idle", "PLAN RESULT UNKNOWN — SEE ROOT-CAUSE DIAGNOSIS"
                robot_state, robot_text = "failed", "EXECUTION STOPPED — SEE ROOT-CAUSE DIAGNOSIS"

        if dry_run and not is_error and stage == "MOVEIT_EXECUTION":
            robot_state, robot_text = "idle", "DRY RUN — PLAN ONLY; NO ROBOT MOTION"

        self._set_phase_label(self.plan_phase_state, plan_text, plan_state)
        self._set_phase_label(self.robot_phase_state, robot_text, robot_state)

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
                f"{self._fmt(pe if pe is not None else None, 3)} m, "
                "orientation="
                f"{self._fmt(oe if oe is not None else None, 3)} rad."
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
                f"TCP position tracking error {pe:.3f} m exceeds configured tolerance "
                f"{float(pos_tol):.3f} m. Check servo tracking and target reachability."
            )
        if oe is not None and ori_tol is not None and oe > float(ori_tol):
            warnings.append(
                f"TCP orientation error {oe:.3f} rad exceeds configured tolerance "
                f"{float(ori_tol):.3f} rad. Check orientation tracking."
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
                    *[self._fmt(row[key], 3) for key in self.POSE_FIELDS]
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
        self.config_source_label.setText("SOURCE: WAITING FOR PLAYER CONFIG REPORT")
        self.config_source_label.setStyleSheet(f"color: {COLORS['yellow']};")
        for label, _digits in self.config_metric_labels.values():
            label.setText("--")
        for label in self.config_joint_limit_labels.values():
            label.setText("--  TO  --")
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
        self.tcp_error_summary.setText("POSITION ERROR: -- m  |  ORIENTATION ERROR: -- rad")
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
            self.config_source_label.setText("SOURCE: WAITING FOR PLAYER CONFIG REPORT")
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
        self._update_stop_diagnosis(data)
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
        target_joints = data.get("joint_desired_rad") or data.get("joint_target_rad") or {}
        joint_errors = data.get("joint_tracking_error_rad") or data.get("joint_error_rad") or {}
        goal_errors = data.get("joint_goal_error_rad") or {}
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

        sequence = data.get("telemetry_sequence")
        sample_age = None
        try:
            sample_age = max(0.0, time.time() - float(data.get("timestamp")))
        except (TypeError, ValueError):
            pass
        tf_stamp = data.get("actual_pose_tf_stamp")
        joint_stamp = data.get("joint_state_source_stamp")
        tf_joint_delta = None
        if tf_stamp is not None and joint_stamp is not None:
            try:
                tf_joint_delta = float(tf_stamp) - float(joint_stamp)
            except (TypeError, ValueError):
                pass
        tracking = data.get("joint_tracking_error_rad") or {}
        goal_error = data.get("joint_goal_error_rad") or {}
        finite_tracking = [
            (name, abs(float(value)))
            for name, value in tracking.items()
            if value is not None
        ]
        finite_goal = [
            (name, abs(float(value)))
            for name, value in goal_error.items()
            if value is not None
        ]
        worst_tracking = max(finite_tracking, key=lambda item: item[1]) if finite_tracking else None
        worst_goal = max(finite_goal, key=lambda item: item[1]) if finite_goal else None
        execution_elapsed = data.get("trajectory_execution_elapsed_sec")
        execution_duration = data.get("trajectory_execution_duration_sec")
        execution_text = (
            f"{float(execution_elapsed):.3f} / {float(execution_duration):.3f} s"
            if execution_elapsed is not None and execution_duration is not None
            else "--"
        )
        limit_analysis = data.get("joint_limit_analysis") or {}
        basis_warnings = []
        for name in ("openarmx_left_joint1", "openarmx_left_joint2"):
            item = limit_analysis.get(name) or {}
            if item.get("urdf_analysis_lower_rad") is not None:
                basis_warnings.append(
                    f"{name.replace('openarmx_left_joint', 'J')}: CONFIG "
                    f"[{self._fmt(item.get('configured_lower_rad'), 3)}, {self._fmt(item.get('configured_upper_rad'), 3)}] rad "
                    f"vs URDF-ANALYSIS [{self._fmt(item.get('urdf_analysis_lower_rad'), 3)}, "
                    f"{self._fmt(item.get('urdf_analysis_upper_rad'), 3)}] rad"
                )

        analysis_lines = [
            (
                f"TELEMETRY SEQUENCE: {sequence if sequence is not None else '--'}  |  "
                f"SAMPLE AGE: {sample_age:.3f} s"
                if sample_age is not None
                else "TELEMETRY SEQUENCE: --  |  SAMPLE AGE: --"
            ),
            (
                f"JOINTSTATE STAMP AGE: {age_text}  |  "
                f"TF/JOINTSTATE STAMP DELTA: {tf_joint_delta:.3f} s"
                if tf_joint_delta is not None
                else f"JOINTSTATE STAMP AGE: {age_text}  |  TF/JOINTSTATE STAMP DELTA: --"
            ),
            (
                f"TCP SOURCE: {data.get('actual_pose_source', '--')}  |  "
                f"TIME ALIGNED: {'YES' if data.get('actual_pose_time_aligned') else 'NO'}  |  "
                f"TF AGE: {self._fmt(data.get('actual_pose_tf_age_sec'), 3)} s"
            ),
            (
                f"TRAJECTORY DESIRED(t): "
                f"{'ACTIVE' if data.get('trajectory_execution_active') else 'FINAL/IDLE'}"
                f"  |  ELAPSED: {execution_text}"
            ),
            (
                f"WORST JOINT TRACKING ERROR: "
                f"{worst_tracking[0] if worst_tracking else '--'} = "
                f"{self._fmt(worst_tracking[1], 3) if worst_tracking else '--'} rad"
            ),
            (
                f"WORST JOINT GOAL ERROR: "
                f"{worst_goal[0] if worst_goal else '--'} = "
                f"{self._fmt(worst_goal[1], 3) if worst_goal else '--'} rad"
            ),
            (
                f"JOINT VELOCITY FEEDBACK: "
                f"{'AVAILABLE' if data.get('joint_feedback_velocity_available') else 'NOT AVAILABLE'}"
                f"  |  EFFORT FEEDBACK: "
                f"{'AVAILABLE' if data.get('joint_feedback_effort_available') else 'NOT AVAILABLE'}"
            ),
            "LIMIT COORDINATE AUDIT (TELEMETRY ONLY): " + (
                " | ".join(basis_warnings)
                if basis_warnings else "not available"
            ),
            "CONTROL SEPARATION: telemetry worker only; no MoveIt action, Servo command, or motion service is issued by this analysis path.",
        ]
        self.analysis_text.setPlainText("\n".join(analysis_lines))

        desired_stamp = data.get("trajectory_desired_stamp_sec")
        joint_desired_delta = data.get("joint_state_vs_desired_stamp_delta_sec")
        interpolation_excess = data.get("trajectory_interpolation_excess_age_sec")
        timing_lines = [
            f"TELEMETRY SEQUENCE: {sequence if sequence is not None else '--'}  | SAMPLE AGE: {self._fmt(sample_age, 3)} s",
            f"JOINTSTATE SOURCE STAMP: {self._fmt(joint_stamp, 3)} s  | FEEDBACK AGE: {age_text}",
            f"DESIRED(t) STAMP: {self._fmt(desired_stamp, 3)} s  | INTERPOLATION EXCESS AGE: {self._fmt(interpolation_excess, 3)} s",
            f"JOINTSTATE STAMP - DESIRED(t) STAMP: {self._fmt(joint_desired_delta, 3)} s  | TF - JOINTSTATE: {self._fmt(tf_joint_delta, 3)} s",
            f"TF STAMP: {self._fmt(tf_stamp, 3)} s  | TF AGE: {self._fmt(data.get('actual_pose_tf_age_sec'), 3)} s  | TCP TIME-ALIGNED: {'YES' if data.get('actual_pose_time_aligned') else 'NO'}",
            f"TRAJECTORY ELAPSED / DURATION: {execution_text}",
        ]
        self.timing_text.setPlainText("\\n".join(timing_lines))
        self._update_execution_phases(data)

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
            goal_error_value = goal_errors.get(name)
            self._set_cell(self.joint_table, row, 1, self._fmt(planned, 3))
            self._set_cell(self.joint_table, row, 2, self._fmt(actual, 3))
            self._set_cell(self.joint_table, row, 3, self._fmt(error, 3))
            self._set_cell(self.joint_table, row, 4, self._fmt(goal_error_value, 3))
            safe_text = (
                f"[{self._fmt(safe_low, 3)}, {self._fmt(safe_high, 3)}]"
                if safe_low is not None and safe_high is not None else "--"
            )
            physical_text = (
                f"[{self._fmt(physical_low, 3)}, {self._fmt(physical_high, 3)}]"
                if physical_low is not None and physical_high is not None else "--"
            )
            self._set_cell(self.joint_table, row, 5, safe_text)
            self._set_cell(self.joint_table, row, 6, physical_text)
            self._set_cell(self.joint_table, row, 7, self._fmt(desired_stamp, 3))
            self._set_cell(self.joint_table, row, 8, self._fmt(joint_stamp, 3))
            self._set_cell(self.joint_table, row, 9, self._fmt(joint_desired_delta, 3))
            self._set_cell(self.joint_table, row, 10, self._fmt(feedback_age, 3))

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
                + f"{worst_joint_name} / MAX RANGE EXCESS {worst_excess:.3f} rad"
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
                err_text = self._fmt(error if error is not None else None, 3)
                if error is not None:
                    err_text += " m"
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
            f"POSITION ERROR: {self._fmt(pe if pe is not None else None, 3)} m"
            f"  |  ORIENTATION ERROR: {self._fmt(oe if oe is not None else None, 3)} rad"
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
                self._fmt(current if current is not None else None, 3))
            self._set_cell(self.correction_table, row, 2,
                self._fmt(sent if sent is not None else None, 3))
        for row in range(3):
            current, sent = current_angular[row], angular[row]
            self._set_cell(self.correction_table, row + 3, 1,
                self._fmt(current if current is not None else None, 3))
            self._set_cell(self.correction_table, row + 3, 2,
                self._fmt(sent if sent is not None else None, 3))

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
                before_text = self._fmt(before if before is not None else None, 3)
                after_text = self._fmt(after if after is not None else None, 3)
                delta_text = self._fmt(delta if delta is not None else None, 3)
                if before is not None: before_text += " m"
                if after is not None: after_text += " m"
                if delta is not None: delta_text += " m"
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
            "JOINT ERROR: time-aligned DESIRED(t) minus current /joint_states feedback; GOAL ERROR is final endpoint minus actual.",
            "TCP SIGNED XYZ ERROR = ACTUAL - TARGET: positive means overshoot; negative means short of target. Linear units are meters.",
            f"POSITION TOLERANCE: {position_tolerance:.3f} m per XYZ axis.",
            f"ORIENTATION TOLERANCE: {orientation_tolerance:.3f} rad geodesic quaternion error.",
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
            previous_row = self.last_followed_waypoint_row
            if previous_row != row_index and 0 <= previous_row < self.waypoint_table.rowCount():
                for column in range(10, 14):
                    self._set_cell(self.waypoint_table, previous_row, column, "--")
            self._set_cell(self.waypoint_table, row_index, 10, self._fmt(desired_stamp, 3))
            self._set_cell(self.waypoint_table, row_index, 11, self._fmt(joint_stamp, 3))
            self._set_cell(self.waypoint_table, row_index, 12, self._fmt(joint_desired_delta, 3))
            self._set_cell(self.waypoint_table, row_index, 13, self._fmt(feedback_age, 3))
            self.waypoint_table.selectRow(row_index)
            # Keep the active waypoint pinned to the fifth visible row on
            # every telemetry update, even if the operator scrolls manually.
            self.waypoint_table.verticalScrollBar().setValue(
                max(0, row_index - 4)
            )
            self.last_followed_waypoint_row = row_index
        elif 0 <= self.last_followed_waypoint_row < self.waypoint_table.rowCount():
            for column in range(10, 14):
                self._set_cell(self.waypoint_table, self.last_followed_waypoint_row, column, "--")
            self.last_followed_waypoint_row = -1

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

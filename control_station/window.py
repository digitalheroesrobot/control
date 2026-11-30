"""Main application window and page composition."""

from ..common import (
    shutil,
    subprocess,
    datetime,
    Qt,
    QTimer,
    QProcess,
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QFrame,
    QLabel,
    QTabWidget,
    QMessageBox,
    QProgressDialog,
    read_terminal_wrapper_pid,
)
from .pages.device import DevicePage
from .pages.parameters import ParametersPage
from .pages.robot_control import RobotControlPage
from .pages.robot_status import RobotStatusPage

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

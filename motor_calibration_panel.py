#!/usr/bin/env python3
"""OpenArmX V10 live motor inspection and guarded joint-position command panel."""

import math
import queue
import threading
import time

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFrame, QLabel, QPushButton,
    QLineEdit, QTableWidget, QTableWidgetItem, QHeaderView, QMessageBox,
)

ROS_IMPORT_ERROR = None
try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from control_msgs.msg import JointTrajectoryControllerState
    from control_msgs.action import FollowJointTrajectory, GripperCommand
except Exception as exc:
    ROS_IMPORT_ERROR = exc

LEFT_JOINTS = [f"openarmx_left_joint{i}" for i in range(1, 8)]
RIGHT_JOINTS = [f"openarmx_right_joint{i}" for i in range(1, 8)]
LEFT_GRIPPER = "openarmx_left_finger_joint1"
RIGHT_GRIPPER = "openarmx_right_finger_joint1"
ALL_JOINTS = LEFT_JOINTS + RIGHT_JOINTS + [LEFT_GRIPPER, RIGHT_GRIPPER]
LIMITS = {
    "openarmx_left_joint1": (-3.344396, 0.905604),
    "openarmx_left_joint2": (-3.2707963268, 0.1292036732),
    "openarmx_left_joint3": (-1.57, 1.57),
    "openarmx_left_joint4": (0.0, 1.8),
    "openarmx_left_joint5": (-1.5, 1.5),
    "openarmx_left_joint6": (-0.75, 0.75),
    "openarmx_left_joint7": (-1.4, 1.4),
    "openarmx_right_joint1": (-1.25, 3.0),
    "openarmx_right_joint2": (-0.1292036732, 3.2707963268),
    "openarmx_right_joint3": (-1.57, 1.57),
    "openarmx_right_joint4": (0.0, 1.8),
    "openarmx_right_joint5": (-1.5, 1.5),
    "openarmx_right_joint6": (-0.75, 0.75),
    "openarmx_right_joint7": (-1.4, 1.4),
    LEFT_GRIPPER: (0.0, 0.044),
    RIGHT_GRIPPER: (0.0, 0.044),
}
MAX_FEEDBACK_AGE = 0.5
REFRESH_MS = 200
DEFAULT_DURATION = 5.0
GRIPPER_MAX_EFFORT = 14.0


class MotorCalibrationPanel(QWidget):
    def __init__(self, colors, log_callback=None, parent=None):
        super().__init__(parent)
        self.c = colors
        self.log_callback = log_callback or (lambda message: None)
        self.lock = threading.Lock()
        self.events = queue.Queue()
        self.actual = {}
        self.velocity = {}
        self.arm_commands = {}
        self.gripper_commands = {LEFT_GRIPPER: None, RIGHT_GRIPPER: None}
        self.last_feedback_time = None
        self.requested_arm_targets = {"left": {}, "right": {}}
        self.target_edits = {}
        self.actual_labels = {}
        self.command_labels = {}
        self.targets_initialized = False
        self.node = self.executor = self.spin_thread = None
        self.ros_ready = False
        self.build_ui()
        self.start_ros()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(REFRESH_MS)

    def build_ui(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        panel = QFrame()
        panel.setObjectName("Panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("MOTOR CALIBRATION / INSPECTION")
        title.setObjectName("Section")
        layout.addWidget(title)
        info = QLabel(
            "16 joints  |  Actual = measured position  |  Command = controller desired "
            "position / last gripper target  |  Target = editable destination  |  radians"
        )
        info.setObjectName("Dim")
        info.setWordWrap(True)
        layout.addWidget(info)

        self.status = QLabel("ROS 2 MOTOR MONITOR: INITIALIZING")
        self.status.setStyleSheet(f"color: {self.c['orange']}; font-weight: bold;")
        layout.addWidget(self.status)

        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(
            ["JOINT", "ACTUAL (rad)", "CURRENT COMMAND (rad)", "TARGET (rad)"]
        )
        self.table.verticalHeader().setVisible(False)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.table.setMinimumHeight(390)
        self.table.setMaximumHeight(430)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for col in (1, 2, 3):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)

        row = 0
        for group, joints in (
            ("LEFT ARM — 7 DOF", LEFT_JOINTS),
            ("RIGHT ARM — 7 DOF", RIGHT_JOINTS),
            ("GRIPPERS", [LEFT_GRIPPER, RIGHT_GRIPPER]),
        ):
            self.table.insertRow(row)
            self.table.setSpan(row, 0, 1, 4)
            heading = QTableWidgetItem(f"  {group}")
            heading.setFlags(Qt.ItemFlag.ItemIsEnabled)
            heading.setForeground(Qt.GlobalColor.cyan)
            self.table.setItem(row, 0, heading)
            row += 1
            for name in joints:
                self.table.insertRow(row)
                item = QTableWidgetItem(name.replace("openarmx_", ""))
                item.setFlags(Qt.ItemFlag.ItemIsEnabled)
                self.table.setItem(row, 0, item)
                actual = QLabel("—")
                command = QLabel("—")
                actual.setAlignment(Qt.AlignmentFlag.AlignCenter)
                command.setAlignment(Qt.AlignmentFlag.AlignCenter)
                target = QLineEdit("0.00000")
                target.setAlignment(Qt.AlignmentFlag.AlignCenter)
                target.setMaximumWidth(120)
                self.table.setCellWidget(row, 1, actual)
                self.table.setCellWidget(row, 2, command)
                self.table.setCellWidget(row, 3, target)
                self.actual_labels[name] = actual
                self.command_labels[name] = command
                self.target_edits[name] = target
                row += 1
        self.table.setRowCount(row)
        layout.addWidget(self.table)

        controls = QHBoxLayout()
        duration_label = QLabel("MOVEMENT DURATION (sec)")
        duration_label.setObjectName("Dim")
        controls.addWidget(duration_label)
        self.duration = QLineEdit(str(DEFAULT_DURATION))
        self.duration.setMaximumWidth(90)
        controls.addWidget(self.duration)
        controls.addStretch()
        layout.addLayout(controls)

        buttons = QHBoxLayout()
        self.set_button = QPushButton("SET TARGETS")
        self.set_button.clicked.connect(self.set_positions)
        self.zero_button = QPushButton("ZERO POSITION")
        self.zero_button.setStyleSheet(
            f"color: {self.c['orange']}; border: 1px solid {self.c['orange']};"
        )
        self.zero_button.clicked.connect(self.zero_position)
        self.hands_button = QPushButton("HANDS UP")
        self.hands_button.clicked.connect(self.hands_up)
        self.copy_button = QPushButton("COPY ACTUAL → TARGETS")
        self.copy_button.clicked.connect(self.copy_actual)
        for button in (self.set_button, self.zero_button, self.hands_button, self.copy_button):
            button.setMinimumHeight(38)
            buttons.addWidget(button)
        layout.addLayout(buttons)

        self.event_label = QLabel("Waiting for ROS 2 joint feedback.")
        self.event_label.setObjectName("Dim")
        self.event_label.setWordWrap(True)
        layout.addWidget(self.event_label)

        safety = QLabel(
            "SAFETY: Commands are blocked unless all 16 joint feedback values are fresh. "
            "ZERO POSITION commands movement to 0 rad; it is NOT encoder/mechanical-zero "
            "calibration. URDF limits do not guarantee collision-free motion. Keep the "
            "physical emergency stop accessible."
        )
        safety.setWordWrap(True)
        safety.setStyleSheet(f"color: {self.c['orange']};")
        layout.addWidget(safety)
        outer.addWidget(panel)

    def start_ros(self):
        if ROS_IMPORT_ERROR is not None:
            self.status.setText(f"ROS 2 IMPORT ERROR: {ROS_IMPORT_ERROR}")
            self.status.setStyleSheet(f"color: {self.c['red']}; font-weight: bold;")
            self.set_controls(False)
            self.log_callback(f"MOTOR MONITOR ROS IMPORT ERROR: {ROS_IMPORT_ERROR}")
            return
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.node = rclpy.create_node("openarmx_motor_dashboard")
            self.node.create_subscription(JointState, "/joint_states", self.joint_callback, 20)
            self.node.create_subscription(
                JointTrajectoryControllerState,
                "/left_joint_trajectory_controller/state", self.controller_callback, 10
            )
            self.node.create_subscription(
                JointTrajectoryControllerState,
                "/right_joint_trajectory_controller/state", self.controller_callback, 10
            )
            self.left_arm_client = ActionClient(
                self.node, FollowJointTrajectory,
                "/left_joint_trajectory_controller/follow_joint_trajectory"
            )
            self.right_arm_client = ActionClient(
                self.node, FollowJointTrajectory,
                "/right_joint_trajectory_controller/follow_joint_trajectory"
            )
            self.left_gripper_client = ActionClient(
                self.node, GripperCommand, "/left_gripper_controller/gripper_cmd"
            )
            self.right_gripper_client = ActionClient(
                self.node, GripperCommand, "/right_gripper_controller/gripper_cmd"
            )
            self.executor = MultiThreadedExecutor(num_threads=2)
            self.executor.add_node(self.node)
            self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.spin_thread.start()
            self.ros_ready = True
            self.status.setText("ROS 2 READY — WAITING FOR LIVE JOINT FEEDBACK")
            self.log_callback("MOTOR MONITOR ROS 2 NODE STARTED.")
        except Exception as exc:
            self.status.setText(f"ROS 2 START ERROR: {exc}")
            self.status.setStyleSheet(f"color: {self.c['red']}; font-weight: bold;")
            self.set_controls(False)
            self.log_callback(f"MOTOR MONITOR ROS 2 START ERROR: {exc}")

    def set_controls(self, enabled):
        for button in (self.set_button, self.zero_button, self.hands_button, self.copy_button):
            button.setEnabled(enabled)

    def joint_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        velocities = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        with self.lock:
            self.actual.update({k: float(v) for k, v in positions.items()})
            self.velocity.update({k: float(v) for k, v in velocities.items()})
            self.last_feedback_time = time.monotonic()
            for name in (LEFT_GRIPPER, RIGHT_GRIPPER):
                if name in positions and self.gripper_commands[name] is None:
                    self.gripper_commands[name] = float(positions[name])

    def controller_callback(self, msg):
        desired = dict(zip(msg.joint_names, msg.desired.positions))
        with self.lock:
            self.arm_commands.update({k: float(v) for k, v in desired.items()})

    def snapshot(self):
        with self.lock:
            return (dict(self.actual), dict(self.arm_commands),
                    dict(self.gripper_commands), self.last_feedback_time)

    def refresh(self):
        actual, arm_commands, gripper_commands, last_time = self.snapshot()
        missing = [n for n in ALL_JOINTS if n not in actual]
        age = None if last_time is None else time.monotonic() - last_time
        healthy = self.ros_ready and age is not None and age <= MAX_FEEDBACK_AGE and not missing
        if not self.ros_ready:
            message = "ROS 2 UNAVAILABLE — MOTOR COMMANDS DISABLED"
        elif age is None:
            message = "WAITING FOR /joint_states — MOTOR COMMANDS DISABLED"
        elif age > MAX_FEEDBACK_AGE:
            message = f"STALE FEEDBACK ({age:.2f}s) — COMMANDS DISABLED"
        elif missing:
            message = "MISSING FEEDBACK: " + ", ".join(missing)
        else:
            message = f"LIVE FEEDBACK OK — 16 JOINTS — AGE {age:.2f}s"
        self.status.setText(message)
        self.status.setStyleSheet(
            f"color: {self.c['green'] if healthy else self.c['orange']}; font-weight: bold;"
        )
        self.set_controls(healthy)
        if not self.targets_initialized and all(n in actual for n in ALL_JOINTS):
            for name in ALL_JOINTS:
                self.target_edits[name].setText(f"{actual[name]:.5f}")
            self.targets_initialized = True
        for name in ALL_JOINTS:
            self.actual_labels[name].setText(f"{actual[name]: .5f}" if name in actual else "—")
            command = (
                gripper_commands.get(name, actual.get(name))
                if name in (LEFT_GRIPPER, RIGHT_GRIPPER)
                else arm_commands.get(name, actual.get(name))
            )
            self.command_labels[name].setText(f"{command: .5f}" if command is not None else "—")
        while True:
            try:
                event = self.events.get_nowait()
                self.event_label.setText(event)
                self.log_callback(event)
            except queue.Empty:
                break

    def get_fresh_actual(self):
        actual, _, _, last_time = self.snapshot()
        if last_time is None or time.monotonic() - last_time > MAX_FEEDBACK_AGE:
            QMessageBox.warning(self, "Feedback error", "Joint feedback is missing or stale. No command sent.")
            return None
        missing = [n for n in ALL_JOINTS if n not in actual]
        if missing:
            QMessageBox.warning(self, "Missing joint feedback", "\n".join(missing))
            return None
        return actual

    def read_targets(self):
        targets, errors = {}, []
        for name in ALL_JOINTS:
            try:
                value = float(self.target_edits[name].text())
                if not math.isfinite(value):
                    raise ValueError()
                low, high = LIMITS[name]
                if value < low or value > high:
                    errors.append(f"{name}: {value:.5f} outside [{low:.5f}, {high:.5f}]")
                targets[name] = value
            except ValueError:
                errors.append(f"{name}: invalid target")
        try:
            duration = float(self.duration.text())
            if not math.isfinite(duration) or duration < 1.0:
                raise ValueError()
        except ValueError:
            duration = None
            errors.append("Movement duration must be >= 1.0 second.")
        if errors:
            QMessageBox.warning(self, "Invalid target", "\n".join(errors))
            return None
        return targets, duration

    def send_arm(self, side, joints, targets, duration):
        client = self.left_arm_client if side == "left" else self.right_arm_client
        if not client.server_is_ready():
            self.events.put(f"ERROR: {side.upper()} arm action server is not ready.")
            return
        trajectory = JointTrajectory()
        trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = [float(targets[n]) for n in joints]
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1_000_000_000)
        trajectory.points = [point]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        try:
            future = client.send_goal_async(goal)
            future.add_done_callback(lambda f, arm=side: self.arm_goal_response(f, arm))
            self.requested_arm_targets[side] = {n: targets[n] for n in joints}
            self.events.put(f"{side.upper()} arm trajectory submitted.")
        except Exception as exc:
            self.events.put(f"ERROR sending {side} arm trajectory: {exc}")

    def arm_goal_response(self, future, side):
        try:
            handle = future.result()
            if not handle.accepted:
                self.events.put(f"ERROR: {side.upper()} arm goal rejected.")
                return
            self.events.put(f"{side.upper()} arm goal accepted.")
            result_future = handle.get_result_async()
            result_future.add_done_callback(lambda f, arm=side: self.arm_result(f, arm))
        except Exception as exc:
            self.events.put(f"ERROR: {side.upper()} arm goal response: {exc}")

    def arm_result(self, future, side):
        try:
            result = future.result().result
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                self.events.put(f"{side.upper()} arm movement completed.")
            else:
                self.events.put(f"WARNING: {side.upper()} arm result {result.error_code}: {result.error_string}")
        except Exception as exc:
            self.events.put(f"ERROR: {side.upper()} arm result: {exc}")

    def send_gripper(self, side, name, position):
        client = self.left_gripper_client if side == "left" else self.right_gripper_client
        if not client.server_is_ready():
            self.events.put(f"ERROR: {side.upper()} gripper action server is not ready.")
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = GRIPPER_MAX_EFFORT
        try:
            future = client.send_goal_async(goal)
            future.add_done_callback(
                lambda f, arm=side, joint=name, pos=float(position):
                    self.gripper_goal_response(f, arm, joint, pos)
            )
            self.events.put(f"{side.upper()} gripper goal submitted.")
        except Exception as exc:
            self.events.put(f"ERROR sending {side} gripper goal: {exc}")

    def gripper_goal_response(self, future, side, name, position):
        try:
            handle = future.result()
            if not handle.accepted:
                self.events.put(f"ERROR: {side.upper()} gripper goal rejected.")
                return
            with self.lock:
                self.gripper_commands[name] = position
            self.events.put(f"{side.upper()} gripper goal accepted.")
            result_future = handle.get_result_async()
            result_future.add_done_callback(lambda f, arm=side, joint=name: self.gripper_result(f, arm, joint))
        except Exception as exc:
            self.events.put(f"ERROR: {side.upper()} gripper response: {exc}")

    def gripper_result(self, future, side, name):
        try:
            result = future.result().result
            self.events.put(
                f"{side.upper()} gripper: position={result.position:.5f}, "
                f"reached_goal={result.reached_goal}, stalled={result.stalled}"
            )
        except Exception as exc:
            self.events.put(f"ERROR: {side.upper()} gripper result: {exc}")

    def send_targets(self, targets, actual, duration):
        for side, joints in (("left", LEFT_JOINTS), ("right", RIGHT_JOINTS)):
            previous = self.requested_arm_targets[side]
            if any(abs(targets[n] - previous.get(n, actual[n])) > 0.001 for n in joints):
                self.send_arm(side, joints, targets, duration)
        for side, name in (("left", LEFT_GRIPPER), ("right", RIGHT_GRIPPER)):
            previous = self.gripper_commands.get(name)
            if previous is None:
                previous = actual[name]
            if abs(targets[name] - previous) > 0.001:
                self.send_gripper(side, name, targets[name])

    def set_positions(self):
        actual = self.get_fresh_actual()
        if actual is None:
            return
        parsed = self.read_targets()
        if parsed is None:
            return
        targets, duration = parsed
        answer = QMessageBox.question(
            self, "Confirm SET",
            "Send the displayed target positions?\nEach arm receives a complete 7-joint trajectory "
            "when a target changes; grippers move only when their targets change.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.send_targets(targets, actual, duration)

    def preset(self, hands_up=False):
        actual = self.get_fresh_actual()
        if actual is None:
            return
        try:
            duration = float(self.duration.text())
            if not math.isfinite(duration) or duration < 1.0:
                raise ValueError()
        except ValueError:
            QMessageBox.warning(self, "Invalid duration", "Enter a duration of at least 1 second.")
            return
        targets = {n: 0.0 for n in ALL_JOINTS}
        if hands_up:
            targets["openarmx_left_joint4"] = 0.2
            targets["openarmx_right_joint4"] = 0.2
        name = "HANDS UP" if hands_up else "ZERO POSITION"
        desc = (
            "Joint 4 on both arms = 0.2 rad; all other joints and grippers = 0 rad."
            if hands_up else
            "All arm joints = 0 rad; both grippers = 0 rad (closed)."
        )
        answer = QMessageBox.question(
            self, f"Confirm {name}",
            f"{desc}\n\nCheck the workspace before continuing.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        for joint in ALL_JOINTS:
            self.target_edits[joint].setText(f"{targets[joint]:.5f}")
        self.send_targets(targets, actual, duration)

    def zero_position(self):
        self.preset(False)

    def hands_up(self):
        self.preset(True)

    def copy_actual(self):
        actual = self.get_fresh_actual()
        if actual is None:
            return
        for name in ALL_JOINTS:
            self.target_edits[name].setText(f"{actual[name]:.5f}")
        self.event_label.setText("Measured positions copied into target fields.")

    def shutdown_ros(self):
        if self.executor is not None:
            try:
                self.executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass
        if self.node is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
        if ROS_IMPORT_ERROR is None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass
        if self.spin_thread is not None and self.spin_thread.is_alive():
            self.spin_thread.join(timeout=1.0)

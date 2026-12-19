#!/usr/bin/env python3

import math
import json
import time
import argparse
from pathlib import Path
from datetime import datetime
import sys
from collections import deque

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, String

from PyQt5.QtCore import QPointF, Qt, QTimer
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QSlider,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class CurveWidget(QWidget):
    """Small dependency-free Qt plot for one NED axis."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.title = title
        self.current = deque(maxlen=300)
        self.target = deque(maxlen=300)
        self.setMinimumHeight(145)

    def append(self, current, target):
        if math.isfinite(current) and math.isfinite(target):
            self.current.append(float(current))
            self.target.append(float(target))
            self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor(250, 250, 250))

        left, right, top, bottom = 58, 12, 24, 22
        plot_width = max(1, self.width() - left - right)
        plot_height = max(1, self.height() - top - bottom)

        painter.setPen(QColor(40, 40, 40))
        painter.drawText(8, 17, self.title)
        painter.setPen(QColor(55, 110, 220))
        painter.drawText(self.width() - 150, 17, "当前")
        painter.setPen(QColor(220, 70, 70))
        painter.drawText(self.width() - 95, 17, "目标")

        values = list(self.current) + list(self.target)
        if not values:
            painter.setPen(QColor(120, 120, 120))
            painter.drawText(left + 10, top + 25, "等待 ROS 位置数据…")
            return

        minimum = min(values)
        maximum = max(values)
        span = max(maximum - minimum, 0.20)
        center = 0.5 * (minimum + maximum)
        minimum = center - 0.60 * span
        maximum = center + 0.60 * span

        painter.setPen(QPen(QColor(220, 220, 220), 1))
        for index in range(5):
            y = top + index * plot_height / 4.0
            painter.drawLine(left, int(y), left + plot_width, int(y))
            value = maximum - index * (maximum - minimum) / 4.0
            painter.setPen(QColor(90, 90, 90))
            painter.drawText(3, int(y + 4), f"{value:.2f}")
            painter.setPen(QPen(QColor(220, 220, 220), 1))

        def make_path(samples):
            path = QPainterPath()
            count = len(samples)
            for index, value in enumerate(samples):
                x = left if count == 1 else left + index * plot_width / (count - 1)
                y = top + (maximum - value) * plot_height / (maximum - minimum)
                if index == 0:
                    path.moveTo(QPointF(x, y))
                else:
                    path.lineTo(QPointF(x, y))
            return path

        painter.setPen(QPen(QColor(55, 110, 220), 2))
        painter.drawPath(make_path(list(self.current)))
        painter.setPen(QPen(QColor(220, 70, 70), 2))
        painter.drawPath(make_path(list(self.target)))


class RosBridge(Node):
    def __init__(self):
        super().__init__("apriltag_pid_tuner")
        self.current = None
        self.target = None
        self.state = "等待控制节点…"
        self.gains = [0.45, 0.00, 0.05, 0.35, 0.00, 0.04, 0.25, 0.00, 0.03]
        self.have_gains = False
        self.gains_rx = self.state_rx = self.current_rx = self.target_rx = 0.0
        self.output = None
        self.gains_callback = None

        tuning_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.gains_publisher = self.create_publisher(
            Float64MultiArray, "/apriltag_pid/gains_command", 10
        )
        self.create_subscription(
            Float64MultiArray,
            "/apriltag_pid/gains_state",
            self._on_gains,
            tuning_qos,
        )
        self.create_subscription(
            PointStamped, "/apriltag_pid/current_position", self._on_current, 10
        )
        self.create_subscription(
            PointStamped, "/apriltag_pid/target_position", self._on_target, 10
        )
        self.create_subscription(String, "/apriltag_pid/state", self._on_state, 10)

    def _on_current(self, message):
        self.current = (message.point.x, message.point.y, message.point.z)
        self.current_rx = time.monotonic()

    def _on_target(self, message):
        self.target = (message.point.x, message.point.y, message.point.z)
        self.target_rx = time.monotonic()

    def _on_state(self, message):
        self.state = message.data
        self.state_rx = time.monotonic()

    def _on_gains(self, message):
        if len(message.data) == 9 and all(math.isfinite(value) for value in message.data):
            self.gains = list(message.data)
            self.have_gains = True
            self.gains_rx = time.monotonic()
            if self.output:
                with (self.output / "gains_readback.jsonl").open("a") as f:
                    f.write(json.dumps({"time": time.time(), "gains": self.gains}) + "\n")
            if self.gains_callback is not None:
                self.gains_callback()

    def publish_gains(self, proposed):
        message = Float64MultiArray()
        message.data = list(proposed)
        self.gains_publisher.publish(message)


class TunerWindow(QMainWindow):
    GAIN_CONFIG = {
        "Kp": (0, 5.0, 0.01),
        "Ki": (1, 2.0, 0.001),
        "Kd": (2, 2.0, 0.001),
    }

    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.ros_node.gains_callback = self.load_selected_axis
        self.updating_controls = False

        self.setWindowTitle("AprilTag PID 调参")
        self.resize(920, 720)
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        self.status_label = QLabel("等待控制节点…")
        self.status_label.setStyleSheet("font-size: 15px; padding: 6px;")
        root.addWidget(self.status_label)

        self.plots = [
            CurveWidget("X / North（m）"),
            CurveWidget("Y / East（m）"),
            CurveWidget("Z / Down（m，数值越小越高）"),
        ]
        for plot in self.plots:
            root.addWidget(plot)

        tuning_box = QGroupBox("PID 参数（选择一个轴后用滑块实时调整）")
        tuning_layout = QGridLayout(tuning_box)
        tuning_layout.addWidget(QLabel("调节轴"), 0, 0)
        self.axis_combo = QComboBox()
        self.axis_combo.addItems(["前后 / 距离误差（m）", "左右 / 水平像素误差 ÷ fx", "上下 / 垂直像素误差 ÷ fy"])
        self.axis_combo.currentIndexChanged.connect(self.load_selected_axis)
        tuning_layout.addWidget(self.axis_combo, 0, 1, 1, 2)

        self.sliders = {}
        self.value_labels = {}
        for row, (name, (_offset, maximum, step)) in enumerate(
            self.GAIN_CONFIG.items(), start=1
        ):
            tuning_layout.addWidget(QLabel(name), row, 0)
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, int(round(maximum / step)))
            slider.valueChanged.connect(self.controls_changed)
            value_label = QLabel("0.000")
            value_label.setMinimumWidth(65)
            tuning_layout.addWidget(slider, row, 1)
            tuning_layout.addWidget(value_label, row, 2)
            self.sliders[name] = slider
            self.value_labels[name] = value_label

        note = QLabel(
            "曲线为 NED 位置；PID 轴为前/右/下。TRACK 使用速度控制时目标位置显示当前点，不能据此评价标签误差。参数以控制器回读为准。"
        )
        note.setWordWrap(True)
        tuning_layout.addWidget(note, 4, 0, 1, 3)
        root.addWidget(tuning_box)
        self.save_button = QPushButton("保存当前回读参数")
        self.save_button.clicked.connect(self.save_gains)
        root.addWidget(self.save_button)

        self.load_selected_axis()

        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.spin_ros_once)
        self.ros_timer.start(10)
        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(self.refresh_display)
        self.plot_timer.start(50)

    def load_selected_axis(self):
        axis = self.axis_combo.currentIndex()
        self.updating_controls = True
        try:
            for name, (offset, _maximum, step) in self.GAIN_CONFIG.items():
                value = self.ros_node.gains[axis * 3 + offset]
                self.sliders[name].setValue(int(round(value / step)))
                self.value_labels[name].setText(f"{value:.3f}")
        finally:
            self.updating_controls = False

    def controls_changed(self):
        if self.updating_controls:
            return
        if not self.ros_node.have_gains or time.monotonic() - self.ros_node.gains_rx > 2:
            return
        axis = self.axis_combo.currentIndex()
        proposed = list(self.ros_node.gains)
        for name, (offset, _maximum, step) in self.GAIN_CONFIG.items():
            value = self.sliders[name].value() * step
            proposed[axis * 3 + offset] = value
            self.value_labels[name].setText(f"{value:.3f}")
        self.ros_node.publish_gains(proposed)

    def save_gains(self):
        if not self.ros_node.have_gains:
            return
        (self.ros_node.output / "final_gains.json").write_text(json.dumps({
            "time": time.time(), "axis_order": ["forward", "right", "down"],
            "gains": self.ros_node.gains, "source": "/apriltag_pid/gains_state"}, indent=2))

    def spin_ros_once(self):
        if rclpy.ok():
            rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def refresh_display(self):
        fresh = time.monotonic() - self.ros_node.state_rx < 2
        gains_fresh = self.ros_node.have_gains and time.monotonic() - self.ros_node.gains_rx < 2
        self.status_label.setText(self.ros_node.state if fresh else "控制器断连 / 状态已过期")
        self.status_label.setStyleSheet("color: black" if fresh else "color: red")
        self.save_button.setEnabled(gains_fresh)
        for slider in self.sliders.values():
            slider.setEnabled(fresh and gains_fresh)
        if time.monotonic() - min(self.ros_node.current_rx, self.ros_node.target_rx) > 1:
            return
        if self.ros_node.current is None or self.ros_node.target is None:
            return
        for axis in range(3):
            self.plots[axis].append(
                self.ros_node.current[axis], self.ros_node.target[axis]
            )

    def closeEvent(self, event):
        self.ros_timer.stop()
        self.plot_timer.stop()
        event.accept()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("tuning_logs") / datetime.now().strftime("%Y%m%d_%H%M%S"))
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = RosBridge()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    node.output = args.output_dir
    print("Tuning readback logs:", node.output.resolve())
    app = QApplication(sys.argv)
    window = TunerWindow(node)
    window.show()
    try:
        return_code = app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())

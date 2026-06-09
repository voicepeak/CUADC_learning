"""CSV 日志节点，ROS1/rospy 版本。

任务目标中的角色：

任务完成后不能只看终端输出，还要能拿出数据证明“什么时候到达、什么时候投放、
当时电量和安全状态如何”。本节点把关键 topic 合并成一张 CSV。
"""

from __future__ import annotations

import csv
import os
from typing import Optional

import rospy

from cuadc_interfaces.msg import (
    DroneState,
    DropStatus,
    DropTarget,
    MissionState,
    SafetyStatus,
)


class LoggerNode:
    """订阅关键状态并定时写入 CSV。

    学习重点：
    - 日志节点不参与控制，只记录证据。
    - 字段设计应覆盖任务状态、位置、视觉、投放、安全五类信息。
    """

    HEADER = [
        "time",
        "mission_state",
        "x",
        "y",
        "z",
        "vx",
        "vy",
        "vz",
        "battery",
        "drop_detected",
        "drop_x_error",
        "drop_y_error",
        "drop_confidence",
        "bottle_1_released",
        "bottle_2_released",
        "safety_ok",
        "safety_reason",
    ]

    def __init__(self) -> None:
        self.drone_state: Optional[DroneState] = None
        self.mission_state: Optional[MissionState] = None
        self.drop_target: Optional[DropTarget] = None
        self.drop_status: Optional[DropStatus] = None
        self.safety_status: Optional[SafetyStatus] = None

        log_dir = os.path.join(os.getcwd(), "logs")
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, "mission_log.csv")
        self.log_file = open(self.log_path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(self.HEADER)
        self.log_file.flush()

        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)
        rospy.Subscriber("/mission/state", MissionState, self._on_mission_state, queue_size=10)
        rospy.Subscriber("/vision/drop_target", DropTarget, self._on_drop_target, queue_size=10)
        rospy.Subscriber("/drop/status", DropStatus, self._on_drop_status, queue_size=10)
        rospy.Subscriber("/safety/status", SafetyStatus, self._on_safety_status, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(1.0), self._write_row)
        rospy.on_shutdown(self._close)
        rospy.loginfo(f"[LOGGER] Writing CSV log to {self.log_path}")

    def _now(self) -> float:
        return rospy.Time.now().to_sec()

    def _on_drone_state(self, msg: DroneState) -> None:
        self.drone_state = msg

    def _on_mission_state(self, msg: MissionState) -> None:
        self.mission_state = msg

    def _on_drop_target(self, msg: DropTarget) -> None:
        self.drop_target = msg

    def _on_drop_status(self, msg: DropStatus) -> None:
        self.drop_status = msg

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        self.safety_status = msg

    def _write_row(self, event=None) -> None:
        del event
        d = self.drone_state
        m = self.mission_state
        t = self.drop_target
        drop = self.drop_status
        safety = self.safety_status

        self.writer.writerow(
            [
                f"{self._now():.3f}",
                m.state if m else "",
                f"{d.x:.3f}" if d else "",
                f"{d.y:.3f}" if d else "",
                f"{d.z:.3f}" if d else "",
                f"{d.vx:.3f}" if d else "",
                f"{d.vy:.3f}" if d else "",
                f"{d.vz:.3f}" if d else "",
                f"{d.battery_percent:.2f}" if d else "",
                t.detected if t else "",
                f"{t.x_error:.3f}" if t else "",
                f"{t.y_error:.3f}" if t else "",
                f"{t.confidence:.2f}" if t else "",
                drop.bottle_1_released if drop else "",
                drop.bottle_2_released if drop else "",
                safety.ok if safety else "",
                safety.reason if safety else "",
            ]
        )
        self.log_file.flush()

    def _close(self) -> None:
        if not self.log_file.closed:
            self.log_file.close()


def main() -> None:
    rospy.init_node("logger_node")
    LoggerNode()
    rospy.spin()


if __name__ == "__main__":
    main()

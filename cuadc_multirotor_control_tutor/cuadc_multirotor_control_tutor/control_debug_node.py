"""教学调试节点，ROS1/rospy 版本。

任务目标中的角色：

学生刚开始不一定能同时理解多个 topic，所以这个节点每秒打印一次任务总览。
它不是控制逻辑的一部分，只是课堂观察工具。
"""

from __future__ import annotations

from typing import Optional

import rospy

from cuadc_interfaces.msg import (
    DroneState,
    DropStatus,
    DropTarget,
    MissionState,
    SafetyStatus,
)


class ControlDebugNode:
    """订阅关键 topic 并打印当前任务概览。

    学习重点：
    - 如果任务卡住，先看 mission、pos、drop_target、drop、safety 五行。
    - 这五行基本能定位是导航、视觉、投放还是安全问题。
    """

    def __init__(self) -> None:
        # 1. 输入缓存：每个 topic 的最新消息都存一份，打印时合成一个总览。
        self.drone_state: Optional[DroneState] = None
        self.mission_state: Optional[MissionState] = None
        self.drop_target: Optional[DropTarget] = None
        self.drop_status: Optional[DropStatus] = None
        self.safety_status: Optional[SafetyStatus] = None

        # 2. ROS 输入接口：调试节点不发布任何控制命令，只订阅关键状态。
        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)
        rospy.Subscriber("/mission/state", MissionState, self._on_mission_state, queue_size=10)
        rospy.Subscriber("/vision/drop_target", DropTarget, self._on_drop_target, queue_size=10)
        rospy.Subscriber("/drop/status", DropStatus, self._on_drop_status, queue_size=10)
        rospy.Subscriber("/safety/status", SafetyStatus, self._on_safety_status, queue_size=10)

        # 3. 定时打印：每秒输出一次，避免 rostopic 太多时学生不知道先看哪里。
        self.timer = rospy.Timer(rospy.Duration(1.0), self._print_debug)

    def _on_drone_state(self, msg: DroneState) -> None:
        """缓存无人机状态。"""

        self.drone_state = msg

    def _on_mission_state(self, msg: MissionState) -> None:
        """缓存任务状态。"""

        self.mission_state = msg

    def _on_drop_target(self, msg: DropTarget) -> None:
        """缓存投放目标视觉结果。"""

        self.drop_target = msg

    def _on_drop_status(self, msg: DropStatus) -> None:
        """缓存投放机构状态。"""

        self.drop_status = msg

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        """缓存安全状态。"""

        self.safety_status = msg

    def _print_debug(self, event=None) -> None:
        """打印当前系统总览。

        这不是日志文件，只是课堂调试视图。日志证据由 logger_node 写 CSV。
        """

        del event
        mission = self.mission_state.state if self.mission_state else "UNKNOWN"
        if self.drone_state:
            pos = (
                f"x={self.drone_state.x:.1f} "
                f"y={self.drone_state.y:.1f} "
                f"z={self.drone_state.z:.1f}"
            )
        else:
            pos = "no /drone/state"

        if self.drop_target:
            drop_target = (
                f"detected={str(self.drop_target.detected).lower()} "
                f"err=({self.drop_target.x_error:.2f}, {self.drop_target.y_error:.2f}) "
                f"conf={self.drop_target.confidence:.2f}"
            )
        else:
            drop_target = "no /vision/drop_target"

        if self.drop_status:
            drop = (
                f"bottle1_released={str(self.drop_status.bottle_1_released).lower()} "
                f"bottle2_released={str(self.drop_status.bottle_2_released).lower()}"
            )
        else:
            drop = "no /drop/status"

        if self.safety_status:
            safety = "ok" if self.safety_status.ok else self.safety_status.reason
        else:
            safety = "no /safety/status"

        rospy.loginfo(
            "\n[DEBUG]\n"
            f"mission: {mission}\n"
            f"pos: {pos}\n"
            f"drop_target: {drop_target}\n"
            f"drop: {drop}\n"
            f"safety: {safety}"
        )


def main() -> None:
    rospy.init_node("control_debug_node")
    ControlDebugNode()
    rospy.spin()


if __name__ == "__main__":
    main()

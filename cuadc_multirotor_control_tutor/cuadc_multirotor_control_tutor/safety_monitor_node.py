"""独立安全监控节点，ROS1/rospy 版本。

任务目标中的角色：

比赛任务不能只考虑“怎么完成”，还必须考虑“什么时候不该继续”。安全判断
独立成节点后，mission_node 不需要混入所有安全规则，只要响应 /safety/status。
"""

from __future__ import annotations

from typing import Optional

import rospy

from cuadc_interfaces.msg import DroneState, MissionState, SafetyStatus


class SafetyMonitorNode:
    """根据无人机状态和任务耗时发布安全状态。

    学习重点：
    - 低电量和超时通常可以尝试 RETURN_HOME。
    - 越界或高度过高更危险，任务节点会进入 ABORT。
    - reason 字段必须说明原因，方便调试和赛后复盘。
    """

    def __init__(self) -> None:
        # 1. 安全阈值：这些参数来自 safety_params.yaml，用于课堂实验不同异常场景。
        self.min_battery_percent = float(rospy.get_param("~min_battery_percent", 20.0))
        self.max_x = float(rospy.get_param("~max_x", 70.0))
        self.min_x = float(rospy.get_param("~min_x", -5.0))
        self.max_abs_y = float(rospy.get_param("~max_abs_y", 10.0))
        self.max_z = float(rospy.get_param("~max_z", 5.0))
        self.max_task_time = float(rospy.get_param("~max_task_time", 300.0))
        publish_rate_hz = float(rospy.get_param("~publish_rate_hz", 2.0))

        # 2. 输入缓存：安全节点只读取事实，不直接控制任务。
        # task_start_time 根据 /mission/state.active 自动开始和结束计时。
        self.drone_state: Optional[DroneState] = None
        self.mission_state: Optional[MissionState] = None
        self.task_start_time: Optional[float] = None

        # 3. ROS 接口：订阅无人机状态和任务状态，发布统一安全状态。
        self.status_pub = rospy.Publisher("/safety/status", SafetyStatus, queue_size=10)
        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)
        rospy.Subscriber("/mission/state", MissionState, self._on_mission_state, queue_size=10)

        # 4. 主循环：安全状态低频发布即可；mission_node 会在自己的 timer 中读取它。
        self.timer = rospy.Timer(rospy.Duration(1.0 / publish_rate_hz), self._publish_status)
        rospy.loginfo("[SAFETY] Safety monitor ready")

    def _now(self) -> float:
        """返回 ROS 时间秒数，用于任务超时判断。"""

        return rospy.Time.now().to_sec()

    def _on_drone_state(self, msg: DroneState) -> None:
        """缓存 /drone/state，用于检查电量、边界和高度。"""

        self.drone_state = msg

    def _on_mission_state(self, msg: MissionState) -> None:
        """缓存 /mission/state，并根据 active 字段维护任务计时起点。"""

        self.mission_state = msg
        if msg.active and self.task_start_time is None:
            self.task_start_time = self._now()
        elif not msg.active:
            self.task_start_time = None

    def _publish_status(self, event=None) -> None:
        """检查安全规则并发布 /safety/status。

        每条规则只负责生成状态和 reason，不直接命令无人机返航。
        真正的任务响应由 mission_node._handle_safety() 完成。
        """

        del event
        status = SafetyStatus()
        status.ok = True
        reasons = []

        if self.drone_state is not None:
            # 低电量通常还能尝试返航，所以 mission_node 会把它处理成 RETURN_HOME。
            if self.drone_state.battery_percent < self.min_battery_percent:
                status.battery_low = True
                reasons.append(
                    f"battery low: {self.drone_state.battery_percent:.1f}% "
                    f"< {self.min_battery_percent:.1f}%"
                )

            out_x = self.drone_state.x > self.max_x or self.drone_state.x < self.min_x
            out_y = abs(self.drone_state.y) > self.max_abs_y
            if out_x or out_y:
                # 越界风险更高，mission_node 会把它处理成 ABORT。
                status.out_of_boundary = True
                reasons.append(
                    f"out of boundary: x={self.drone_state.x:.1f}, "
                    f"y={self.drone_state.y:.1f}"
                )

            if self.drone_state.z > self.max_z:
                # 高度过高同样属于危险异常，任务节点会中止。
                status.altitude_too_high = True
                reasons.append(
                    f"altitude too high: z={self.drone_state.z:.1f} > {self.max_z:.1f}"
                )

        if self.task_start_time is not None:
            # 超时只在任务 active 时计时，IDLE / FINISHED / ABORT 不继续累计。
            elapsed = self._now() - self.task_start_time
            if elapsed > self.max_task_time:
                status.timeout = True
                reasons.append(f"mission timeout: {elapsed:.1f}s > {self.max_task_time:.1f}s")

        if reasons:
            status.ok = False
            status.reason = "; ".join(reasons)
        else:
            status.reason = "ok"

        self.status_pub.publish(status)


def main() -> None:
    rospy.init_node("safety_monitor_node")
    SafetyMonitorNode()
    rospy.spin()


if __name__ == "__main__":
    main()

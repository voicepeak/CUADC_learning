"""简化无人机运动仿真节点，ROS1/rospy 版本。

任务目标中的角色：

mission_node 只会发布“想去哪里”或“想以什么速度移动”。这个节点负责把
这些 setpoint 变成可观察的 /drone/state，让学生看到状态机如何驱动位置变化。

运动模型只用于教学：位置目标会逐渐靠近，速度目标会积分更新位置，z 轴不会低于 0。
"""

from __future__ import annotations

from typing import Optional

import rospy
from geometry_msgs.msg import Point, Vector3

from cuadc_interfaces.msg import DroneState
from cuadc_multirotor_control_tutor.common import clamp, distance_3d


class SimDroneNode:
    """模拟多旋翼的位置和电池状态。

    学习重点：
    - 位置 setpoint 不等于瞬移，真实无人机也需要一段时间接近目标。
    - 速度 setpoint 适合视觉闭环对准这类连续微调。
    - 电池下降用于触发 safety_monitor_node 的低电量保护。
    """

    def __init__(self) -> None:
        self.battery_percent = float(rospy.get_param("~initial_battery_percent", 100.0))
        self.battery_drain_per_second = float(
            rospy.get_param("~battery_drain_per_second", 0.02)
        )
        self.position_speed = float(rospy.get_param("~position_speed", 2.0))
        self.max_velocity_command = float(rospy.get_param("~max_velocity_command", 1.0))
        self.publish_rate_hz = float(rospy.get_param("~publish_rate_hz", 10.0))
        self.velocity_command_timeout = float(
            rospy.get_param("~velocity_command_timeout", 0.5)
        )

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.yaw = 0.0
        self.armed = False
        self.mode = "STANDBY"
        self.landed = True

        self.position_target: Optional[Point] = None
        self.velocity_target = Vector3()
        self.control_mode = "idle"
        self.last_velocity_time = self._now()
        self.last_update_time = self._now()

        self.state_pub = rospy.Publisher("/drone/state", DroneState, queue_size=10)
        rospy.Subscriber(
            "/control/position_setpoint", Point, self._on_position_setpoint, queue_size=10
        )
        rospy.Subscriber(
            "/control/velocity_setpoint", Vector3, self._on_velocity_setpoint, queue_size=10
        )

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate_hz), self._on_timer)
        rospy.loginfo("[DRONE] Sim drone ready")

    def _now(self) -> float:
        return rospy.Time.now().to_sec()

    def _on_position_setpoint(self, msg: Point) -> None:
        """收到位置目标。

        对应任务阶段：TAKEOFF、GO_TO_DROP_ZONE、GO_TO_RECON_ZONE、
        RETURN_HOME、LANDING。
        """

        self.position_target = msg
        self.control_mode = "position"
        if msg.z > 0.05:
            self.armed = True
            self.mode = "POSITION"
            self.landed = False
        rospy.logdebug(
            f"[DRONE] Position target x={msg.x:.1f} y={msg.y:.1f} z={msg.z:.1f}"
        )

    def _on_velocity_setpoint(self, msg: Vector3) -> None:
        """收到速度目标。

        对应任务阶段：ALIGN_DROP_TARGET。视觉对准需要不断小幅调整，
        所以用速度控制比直接给位置点更直观。
        """

        self.velocity_target = msg
        self.control_mode = "velocity"
        self.last_velocity_time = self._now()
        if self.z > 0.05:
            self.armed = True
            self.mode = "VELOCITY"
            self.landed = False

    def _on_timer(self, event) -> None:
        del event
        now = self._now()
        dt = max(0.001, now - self.last_update_time)
        self.last_update_time = now

        if self.control_mode == "position" and self.position_target is not None:
            self._step_position_control(dt)
        elif self.control_mode == "velocity":
            if now - self.last_velocity_time <= self.velocity_command_timeout:
                self._step_velocity_control(dt)
            else:
                self.vx = 0.0
                self.vy = 0.0
                self.vz = 0.0

        self.z = max(0.0, self.z)
        self.battery_percent = max(
            0.0, self.battery_percent - self.battery_drain_per_second * dt
        )
        if self.z <= 0.03 and self.control_mode == "position":
            target_z = self.position_target.z if self.position_target is not None else 0.0
            if target_z <= 0.03:
                self.z = 0.0
                self.vx = self.vy = self.vz = 0.0
                self.landed = True
                self.armed = False
                self.mode = "LANDED"

        self._publish_state()

    def _step_position_control(self, dt: float) -> None:
        """向位置目标逐步靠近。

        这里故意不用复杂动力学，只保留“目标点 -> 慢慢靠近”的直觉。
        """

        assert self.position_target is not None
        tx = self.position_target.x
        ty = self.position_target.y
        tz = max(0.0, self.position_target.z)
        distance = distance_3d(self.x, self.y, self.z, tx, ty, tz)

        if distance < 1e-4:
            self.vx = self.vy = self.vz = 0.0
            return

        step = min(self.position_speed * dt, distance)
        ratio = step / distance
        new_x = self.x + (tx - self.x) * ratio
        new_y = self.y + (ty - self.y) * ratio
        new_z = self.z + (tz - self.z) * ratio

        self.vx = (new_x - self.x) / dt
        self.vy = (new_y - self.y) / dt
        self.vz = (new_z - self.z) / dt
        self.x = new_x
        self.y = new_y
        self.z = new_z

    def _step_velocity_control(self, dt: float) -> None:
        """根据速度命令积分位置。

        速度命令会被限幅，避免视觉误差异常时让仿真无人机突然大幅移动。
        """

        self.vx = clamp(self.velocity_target.x, -self.max_velocity_command, self.max_velocity_command)
        self.vy = clamp(self.velocity_target.y, -self.max_velocity_command, self.max_velocity_command)
        self.vz = clamp(self.velocity_target.z, -self.max_velocity_command, self.max_velocity_command)
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z = max(0.0, self.z + self.vz * dt)

    def _publish_state(self) -> None:
        """发布 /drone/state，供任务、安全、视觉、日志节点使用。"""

        msg = DroneState()
        msg.connected = True
        msg.armed = self.armed
        msg.mode = self.mode
        msg.x = float(self.x)
        msg.y = float(self.y)
        msg.z = float(self.z)
        msg.vx = float(self.vx)
        msg.vy = float(self.vy)
        msg.vz = float(self.vz)
        msg.yaw = float(self.yaw)
        msg.battery_percent = float(self.battery_percent)
        msg.landed = self.landed
        self.state_pub.publish(msg)


def main() -> None:
    rospy.init_node("sim_drone_node")
    SimDroneNode()
    rospy.spin()


if __name__ == "__main__":
    main()

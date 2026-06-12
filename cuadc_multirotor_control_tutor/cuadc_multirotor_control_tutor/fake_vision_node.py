"""假视觉识别节点，ROS1/rospy 版本。

任务目标中的角色：

到达投放区后，任务节点需要知道“目标有没有被看到、偏差多大、置信度多高”。
到达侦察区后，任务节点需要知道“识别到了哪些危险品标识”。这个节点用模拟
数据提供这些信息，未来可以被 real_vision_node 替换。
"""

import rospy
from typing import Optional

from cuadc_interfaces.msg import DroneState, DropTarget, ReconTarget
from cuadc_multirotor_control_tutor.common import clamp, distance_2d


class FakeVisionNode:
    """发布模拟视觉检测结果。

    学习重点：
    - 视觉节点只负责识别，不决定任务是否投放。
    - mission_node 根据 confidence 和误差阈值决定是否进入对准或投放。
    """

    def __init__(self) -> None:
        # 1. 视觉场景参数：投放区、侦察区和检测半径必须与 mission_node 的任务点一致。
        # disable_drop_target 用于课堂实验，模拟“视觉始终找不到目标”。
        self.drop_zone_x = float(rospy.get_param("~drop_zone_x", 30.0))
        self.drop_zone_y = float(rospy.get_param("~drop_zone_y", 0.0))
        self.recon_zone_x = float(rospy.get_param("~recon_zone_x", 55.0))
        self.recon_zone_y = float(rospy.get_param("~recon_zone_y", 0.0))
        self.detection_radius = float(rospy.get_param("~detection_radius", 5.0))
        self.disable_drop_target = bool(rospy.get_param("~disable_drop_target", False))

        # 2. 输入缓存和模拟样本：视觉结果由无人机当前位置推导出来；
        # recon_samples 用来模拟多次识别结果，其中低置信度样本会被 mission_node 忽略。
        self.drone_state: Optional[DroneState] = None
        self.last_drop_log_time = 0.0
        self.recon_index = 0
        self.recon_samples = [
            ("flammable", 0.92),
            ("corrosive", 0.87),
            ("toxic", 0.63),
        ]

        # 3. ROS 接口：发布两类视觉结果，订阅无人机状态作为生成视觉数据的依据。
        self.drop_pub = rospy.Publisher("/vision/drop_target", DropTarget, queue_size=10)
        self.recon_pub = rospy.Publisher("/vision/recon_targets", ReconTarget, queue_size=10)
        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)

        # 4. 主循环：每 0.2 秒根据当前位置重新发布一次模拟视觉结果。
        self.timer = rospy.Timer(rospy.Duration(0.2), self._on_timer)
        rospy.loginfo("[VISION] Fake vision ready")

    def _now(self) -> float:
        """返回 ROS 时间秒数，用于控制日志输出频率。"""

        return rospy.Time.now().to_sec()

    def _on_drone_state(self, msg: DroneState) -> None:
        """缓存 /drone/state。

        假视觉节点不控制无人机，只根据无人机当前位置判断目标是否应当被看见。
        """

        self.drone_state = msg

    def _on_timer(self, event) -> None:
        """视觉主循环。

        投放目标和侦察目标是两类不同任务输入，因此分成两个发布函数。
        """

        del event
        self._publish_drop_target()
        self._publish_recon_target()

    def _publish_drop_target(self) -> None:
        """发布投放目标检测结果。

        当无人机接近 x=30 投放区时，模拟检测到目标；误差随无人机和目标的
        相对位置变化。学生可以观察 /vision/drop_target 如何影响
        /control/velocity_setpoint。
        """

        msg = DropTarget()
        msg.target_id = 1

        # 没有无人机状态时无法判断相机是否在目标附近；实验开关打开时强制看不到目标。
        if self.drone_state is None or self.disable_drop_target:
            msg.detected = False
            self.drop_pub.publish(msg)
            return

        distance = distance_2d(
            self.drone_state.x, self.drone_state.y, self.drop_zone_x, self.drop_zone_y
        )

        # 简化假设：无人机进入检测半径且高度足够时，视觉就能看到投放目标。
        if distance <= self.detection_radius and self.drone_state.z > 1.0:
            msg.detected = True
            # x_error 表示图像横向误差，对应机体系 y 方向修正；y_error 对应 x 方向修正。
            msg.x_error = clamp((self.drop_zone_y - self.drone_state.y) * 0.4, -1.0, 1.0)
            msg.y_error = clamp((self.drop_zone_x - self.drone_state.x) * 0.4, -1.0, 1.0)
            msg.confidence = clamp(0.95 - distance * 0.04, 0.55, 0.95)
            msg.estimated_distance = float(distance)
            now = self._now()
            if now - self.last_drop_log_time > 2.0:
                self.last_drop_log_time = now
                rospy.loginfo(
                    "[VISION] Drop target detected "
                    f"err=({msg.x_error:.2f}, {msg.y_error:.2f}) "
                    f"confidence={msg.confidence:.2f}"
                )
        else:
            msg.detected = False
            msg.confidence = 0.0
            msg.estimated_distance = float(distance)

        self.drop_pub.publish(msg)

    def _publish_recon_target(self) -> None:
        """发布侦察区危险品标识识别结果。

        mission_node 只接受 confidence > 0.8 的结果，这能帮助学生理解：
        视觉识别不是“看到就信”，必须有置信度门槛。
        """

        if self.drone_state is None:
            return

        distance = distance_2d(
            self.drone_state.x, self.drone_state.y, self.recon_zone_x, self.recon_zone_y
        )

        # 不在侦察区附近或高度太低时，不发布侦察结果。
        if distance > self.detection_radius or self.drone_state.z < 1.0:
            return

        # 每次循环轮流取一个样本，模拟视觉模型连续输出多个识别结果。
        label, confidence = self.recon_samples[self.recon_index % len(self.recon_samples)]
        self.recon_index += 1

        msg = ReconTarget()
        msg.detected = True
        msg.label = label
        msg.confidence = float(confidence)
        msg.x = float(self.recon_zone_x)
        msg.y = float(self.recon_zone_y)
        msg.z = float(self.drone_state.z)
        self.recon_pub.publish(msg)


def main() -> None:
    rospy.init_node("fake_vision_node")
    FakeVisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()

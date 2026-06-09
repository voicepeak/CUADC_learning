"""模拟投放机构节点，ROS1/rospy 版本。

任务目标中的角色：

mission_node 不应该自己维护所有机构细节。它只发布 /drop/command；
drop_control_node 负责判断瓶子是否还在、是否已释放，并发布 /drop/status。

本节点只改变软件状态，不驱动 GPIO/PWM/舵机。真实投放机构应在拆桨、
隔离人员并完成安全评审后单独接入。
"""

import rospy

from cuadc_interfaces.msg import DropCommand, DropStatus


class DropControlNode:
    """接收投放命令并发布两瓶水的模拟释放状态。

    学习重点：
    - command topic 表示动作请求。
    - status topic 表示机构当前状态。
    - 重复释放必须被拒绝，真实机构也需要这种保护。
    """

    def __init__(self) -> None:
        self.bottle_1_loaded = True
        self.bottle_2_loaded = True
        self.bottle_1_released = False
        self.bottle_2_released = False
        self.last_event = "both bottles loaded"

        self.status_pub = rospy.Publisher("/drop/status", DropStatus, queue_size=10)
        rospy.Subscriber("/drop/command", DropCommand, self._on_drop_command, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(0.2), self._publish_status)
        rospy.loginfo("[DROP] Drop control ready")

    def _on_drop_command(self, msg: DropCommand) -> None:
        """处理投放命令。

        这里故意写出 bottle_id 分支，方便学生看到“第几瓶”如何映射到
        具体机构状态。
        """

        if not msg.release:
            return

        if msg.bottle_id == 1:
            if self.bottle_1_released:
                self.last_event = "bottle 1 duplicate release ignored"
                rospy.logwarn(f"[DROP] {self.last_event}")
                return
            self.bottle_1_loaded = False
            self.bottle_1_released = True
            self.last_event = "bottle 1 released successfully"
            rospy.loginfo("[DROP] Bottle 1 released successfully")
        elif msg.bottle_id == 2:
            if self.bottle_2_released:
                self.last_event = "bottle 2 duplicate release ignored"
                rospy.logwarn(f"[DROP] {self.last_event}")
                return
            self.bottle_2_loaded = False
            self.bottle_2_released = True
            self.last_event = "bottle 2 released successfully"
            rospy.loginfo("[DROP] Bottle 2 released successfully")
        else:
            self.last_event = f"unknown bottle id {msg.bottle_id}"
            rospy.logwarn(f"[DROP] {self.last_event}")

        self._publish_status()

    def _publish_status(self, event=None) -> None:
        del event
        msg = DropStatus()
        msg.bottle_1_loaded = self.bottle_1_loaded
        msg.bottle_2_loaded = self.bottle_2_loaded
        msg.bottle_1_released = self.bottle_1_released
        msg.bottle_2_released = self.bottle_2_released
        msg.last_event = self.last_event
        self.status_pub.publish(msg)


def main() -> None:
    rospy.init_node("drop_control_node")
    DropControlNode()
    rospy.spin()


if __name__ == "__main__":
    main()

"""CUADC 教学任务状态机节点，ROS1/rospy 版本。

阅读方法：

1. 先看 ``MissionPhase`` 中有哪些状态。
2. 再看 ``_run_state()``，理解状态名如何分发到具体函数。
3. 最后逐个看 ``_run_*`` 函数，每个函数都对应一个明确任务目标。

本节点只做任务级控制：决定什么时候起飞、去哪里、何时对准、何时投放。
它不会直接控制电机，也不会连接真实 PX4/MAVROS。
"""

from __future__ import annotations

from typing import Dict, Optional

import rospy
from geometry_msgs.msg import Point, Vector3

from cuadc_interfaces.msg import (
    DroneState,
    DropCommand,
    DropStatus,
    DropTarget,
    MissionState,
    ReconTarget,
    SafetyStatus,
)
from cuadc_interfaces.srv import (
    AbortMission,
    AbortMissionResponse,
    StartMission,
    StartMissionResponse,
)
from cuadc_multirotor_control_tutor.common import clamp, distance_3d
from cuadc_multirotor_control_tutor.states import MissionPhase, is_active_state


class MissionNode:
    """核心任务状态机。

    状态机的输出只有两类：位置/速度 setpoint 和投放命令。真实飞控接入时，
    可以把这些 setpoint 替换成 MAVROS/PX4 支持的接口。

    教学重点：

    - topic 负责连续状态，例如 /drone/state、/safety/status。
    - service 负责一次性命令，例如 /mission/start、/mission/abort。
    - 状态机负责把“比赛任务目标”变成“什么时候发布什么控制命令”。
    """

    def __init__(self) -> None:
        self._read_parameters()

        self.state = MissionPhase.IDLE
        self.state_enter_time = self._now()
        self.mission_start_time: Optional[float] = None
        self.detail = "waiting for /mission/start"

        self.drone_state: Optional[DroneState] = None
        self.drop_target: Optional[DropTarget] = None
        self.drop_status: Optional[DropStatus] = None
        self.safety_status: Optional[SafetyStatus] = None

        self.centered_since: Optional[float] = None
        self.target_missing_since: Optional[float] = None
        self.drop_1_command_sent = False
        self.drop_2_command_sent = False
        self.drop_2_wait_start: Optional[float] = None
        self.accepted_recon_targets: Dict[str, float] = {}
        self.recon_reported = False

        # 输出 1：任务状态。调试、日志和安全监控都会看这个 topic。
        self.mission_pub = rospy.Publisher("/mission/state", MissionState, queue_size=10)

        # 输出 2：位置目标。用于起飞、去投放区、去侦察区、返航、降落。
        self.position_pub = rospy.Publisher(
            "/control/position_setpoint", Point, queue_size=10
        )

        # 输出 3：速度目标。只在视觉对准 ALIGN_DROP_TARGET 阶段使用。
        self.velocity_pub = rospy.Publisher(
            "/control/velocity_setpoint", Vector3, queue_size=10
        )

        # 输出 4：投放命令。任务节点只说“释放第几瓶”，不直接模拟机构细节。
        self.drop_command_pub = rospy.Publisher("/drop/command", DropCommand, queue_size=10)

        # 输入：任务状态机需要知道无人机、视觉、安全和投放机构的最新状态。
        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)
        rospy.Subscriber("/vision/drop_target", DropTarget, self._on_drop_target, queue_size=10)
        rospy.Subscriber(
            "/vision/recon_targets", ReconTarget, self._on_recon_target, queue_size=10
        )
        rospy.Subscriber("/safety/status", SafetyStatus, self._on_safety_status, queue_size=10)
        rospy.Subscriber("/drop/status", DropStatus, self._on_drop_status, queue_size=10)

        rospy.Service("/mission/start", StartMission, self._handle_start)
        rospy.Service("/mission/abort", AbortMission, self._handle_abort)

        self.timer = rospy.Timer(rospy.Duration(0.2), self._on_timer)
        rospy.loginfo("[MISSION] Mission node ready. Call /mission/start to begin.")

    def _read_parameters(self) -> None:
        """读取教学参数。

        这些参数放在 YAML 中，是为了让学生能通过“改参数 -> 看任务变化”
        学习控制逻辑，而不是一开始就改代码。
        """

        defaults = {
            "flight_height": 2.5,
            "drop_zone_x": 30.0,
            "drop_zone_y": 0.0,
            "recon_zone_x": 55.0,
            "recon_zone_y": 0.0,
            "home_x": 0.0,
            "home_y": 0.0,
            "position_tolerance": 0.25,
            "landing_tolerance": 0.08,
            "target_confidence_threshold": 0.75,
            "target_center_threshold": 0.08,
            "target_center_hold_time": 1.0,
            "target_lost_timeout": 5.0,
            "search_timeout": 12.0,
            "recon_timeout": 10.0,
            "second_bottle_delay": 1.0,
            "max_task_time": 300.0,
            "precheck_timeout": 5.0,
            "recon_confidence_threshold": 0.8,
            "align_kx": 0.5,
            "align_ky": 0.5,
            "max_align_speed": 0.4,
        }
        for name, default in defaults.items():
            setattr(self, name, float(rospy.get_param(f"~{name}", default)))

    def _now(self) -> float:
        return rospy.Time.now().to_sec()

    def _state_elapsed(self) -> float:
        return self._now() - self.state_enter_time

    def _mission_elapsed(self) -> float:
        if self.mission_start_time is None:
            return 0.0
        return self._now() - self.mission_start_time

    def _on_drone_state(self, msg: DroneState) -> None:
        self.drone_state = msg

    def _on_drop_target(self, msg: DropTarget) -> None:
        self.drop_target = msg

    def _on_drop_status(self, msg: DropStatus) -> None:
        self.drop_status = msg

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        self.safety_status = msg

    def _on_recon_target(self, msg: ReconTarget) -> None:
        """侦察目标回调。

        只有 SEARCH_RECON_TARGET 阶段才记录识别结果，避免无人机还没到侦察区时
        提前接受视觉节点发布的数据。
        """

        if self.state != MissionPhase.SEARCH_RECON_TARGET or not msg.detected:
            return

        if msg.confidence > self.recon_confidence_threshold:
            old_confidence = self.accepted_recon_targets.get(msg.label)
            if old_confidence is None or msg.confidence > old_confidence:
                self.accepted_recon_targets[msg.label] = msg.confidence
                rospy.loginfo(
                    f"[RECON] Accepted target: {msg.label} confidence={msg.confidence:.2f}"
                )
        else:
            rospy.loginfo(
                f"[RECON] Ignored target: {msg.label} confidence={msg.confidence:.2f}"
            )

    def _handle_start(self, request) -> StartMissionResponse:
        """处理 /mission/start。

        service 的教学意义：启动任务是一次性动作，不需要持续发布，所以用 service
        比用 topic 更清楚。
        """

        del request
        if self.state not in {MissionPhase.IDLE, MissionPhase.FINISHED, MissionPhase.ABORT}:
            return StartMissionResponse(
                accepted=False,
                message=f"mission already running in {self.state.value}",
            )

        self._reset_for_new_mission()
        self.mission_start_time = self._now()
        self._transition(MissionPhase.PRECHECK, "start service accepted")
        return StartMissionResponse(accepted=True, message="mission started")

    def _handle_abort(self, request) -> AbortMissionResponse:
        """处理 /mission/abort，用于人工中止任务。"""

        reason = request.reason or "manual abort"
        self._transition(MissionPhase.ABORT, reason)
        return AbortMissionResponse(accepted=True, message=f"mission aborted: {reason}")

    def _reset_for_new_mission(self) -> None:
        """每次新任务开始前，清空上一轮任务留下的临时状态。"""

        self.centered_since = None
        self.target_missing_since = None
        self.drop_1_command_sent = False
        self.drop_2_command_sent = False
        self.drop_2_wait_start = None
        self.accepted_recon_targets.clear()
        self.recon_reported = False
        self.detail = "new mission"

    def _transition(self, new_state: MissionPhase, reason: str = "") -> None:
        """切换任务状态。

        教学重点：
        状态切换不只是改一个变量，还要重置和该状态相关的计时器、标志位，
        并打印日志。这样学生能从终端看到完整任务链路。
        """

        if self.state == new_state:
            return

        old_state = self.state
        self.state = new_state
        self.state_enter_time = self._now()
        self.detail = reason

        if new_state in {MissionPhase.SEARCH_DROP_TARGET, MissionPhase.ALIGN_DROP_TARGET}:
            self.target_missing_since = None
            self.centered_since = None
        elif new_state == MissionPhase.DROP_BOTTLE_1:
            self.drop_1_command_sent = False
        elif new_state == MissionPhase.DROP_BOTTLE_2:
            self.drop_2_command_sent = False
            self.drop_2_wait_start = self._now()
        elif new_state == MissionPhase.SEARCH_RECON_TARGET:
            self.recon_reported = False
        elif new_state in {MissionPhase.FINISHED, MissionPhase.ABORT}:
            self._publish_velocity(0.0, 0.0, 0.0)

        if reason:
            rospy.loginfo(f"[MISSION] {old_state.value} -> {new_state.value}: {reason}")
        else:
            rospy.loginfo(f"[MISSION] {old_state.value} -> {new_state.value}")

    def _on_timer(self, event) -> None:
        del event
        # 每 0.2 秒执行一次：先看安全，再跑当前状态，最后发布任务状态。
        # 这样安全异常能尽快打断任务。
        self._handle_safety()
        self._run_state()
        self._publish_mission_state()

    def _handle_safety(self) -> None:
        """响应独立安全节点的状态。

        任务节点不自己判断电量、边界和超时，这些由 safety_monitor_node 做。
        mission_node 只负责根据 /safety/status 决定返航还是中止。
        """

        if self.safety_status is None or self.safety_status.ok:
            return
        if self.state in {
            MissionPhase.IDLE,
            MissionPhase.RETURN_HOME,
            MissionPhase.LANDING,
            MissionPhase.FINISHED,
            MissionPhase.ABORT,
        }:
            return

        reason = self.safety_status.reason or "safety status not ok"
        if self.safety_status.battery_low or self.safety_status.timeout:
            self._transition(MissionPhase.RETURN_HOME, f"safety return: {reason}")
        else:
            self._transition(MissionPhase.ABORT, f"safety abort: {reason}")

    def _run_state(self) -> None:
        """根据当前状态调用对应的执行函数。

        初学者读状态机时，先看这里。这里就是任务流程目录：
        PRECHECK -> ARMING -> TAKEOFF -> ...
        """

        if self.state == MissionPhase.IDLE:
            return
        if self.state == MissionPhase.PRECHECK:
            self._run_precheck()
        elif self.state == MissionPhase.ARMING:
            self._run_arming()
        elif self.state == MissionPhase.TAKEOFF:
            self._run_takeoff()
        elif self.state == MissionPhase.GO_TO_DROP_ZONE:
            self._run_go_to_drop_zone()
        elif self.state == MissionPhase.SEARCH_DROP_TARGET:
            self._run_search_drop_target()
        elif self.state == MissionPhase.ALIGN_DROP_TARGET:
            self._run_align_drop_target()
        elif self.state == MissionPhase.DROP_BOTTLE_1:
            self._run_drop_bottle_1()
        elif self.state == MissionPhase.DROP_BOTTLE_2:
            self._run_drop_bottle_2()
        elif self.state == MissionPhase.GO_TO_RECON_ZONE:
            self._run_go_to_recon_zone()
        elif self.state == MissionPhase.SEARCH_RECON_TARGET:
            self._run_search_recon_target()
        elif self.state == MissionPhase.RECORD_RECON_RESULT:
            self._run_record_recon_result()
        elif self.state == MissionPhase.RETURN_HOME:
            self._run_return_home()
        elif self.state == MissionPhase.LANDING:
            self._run_landing()
        elif self.state == MissionPhase.ABORT:
            self._publish_velocity(0.0, 0.0, 0.0)

    def _run_precheck(self) -> None:
        """目标：起飞前确认系统可以执行任务。

        输入依据：
        - /drone/state：仿真无人机是否 connected。
        - /safety/status：安全监控是否 ok。

        退出条件：
        - 检查通过 -> ARMING。
        - 没有状态或安全失败 -> ABORT。
        """

        if self.safety_status is not None and not self.safety_status.ok:
            self._transition(MissionPhase.ABORT, f"precheck failed: {self.safety_status.reason}")
            return
        if self.drone_state is None:
            if self._state_elapsed() > self.precheck_timeout:
                self._transition(MissionPhase.ABORT, "precheck timeout: no /drone/state")
            return
        if not self.drone_state.connected:
            self._transition(MissionPhase.ABORT, "precheck failed: drone not connected")
            return

        rospy.loginfo("[MISSION] PRECHECK passed")
        self._transition(MissionPhase.ARMING, "drone connected and safety ok")

    def _run_arming(self) -> None:
        """目标：模拟真实任务中的解锁阶段。

        本项目不会执行真实 MAVROS arming，只保留这个状态让学生知道：
        真机任务中“起飞前解锁”应当是一个独立、可检查、可失败的步骤。
        """

        if self._state_elapsed() > 1.0:
            rospy.loginfo("[MISSION] Vehicle armed")
            self._transition(MissionPhase.TAKEOFF, "arming complete")

    def _run_takeoff(self) -> None:
        """目标：发布起飞高度位置目标，让无人机上升到 flight_height。"""

        self._publish_position(self.home_x, self.home_y, self.flight_height)
        if self._arrived(self.home_x, self.home_y, self.flight_height):
            self._transition(MissionPhase.GO_TO_DROP_ZONE, "takeoff altitude reached")

    def _run_go_to_drop_zone(self) -> None:
        """目标：飞到投放区。

        输出：
        - /control/position_setpoint = (drop_zone_x, drop_zone_y, flight_height)

        退出条件：
        - /drone/state 的位置足够接近投放区。
        """

        self._publish_position(self.drop_zone_x, self.drop_zone_y, self.flight_height)
        if self._arrived(self.drop_zone_x, self.drop_zone_y, self.flight_height):
            self._transition(MissionPhase.SEARCH_DROP_TARGET, "arrived at drop zone")

    def _run_search_drop_target(self) -> None:
        """目标：到达投放区后等待视觉节点发现目标。

        输入：
        - /vision/drop_target

        退出条件：
        - detected=true 且 confidence 超过阈值 -> ALIGN_DROP_TARGET。
        - 搜索超时 -> ABORT。
        """

        self._publish_position(self.drop_zone_x, self.drop_zone_y, self.flight_height)
        if self._valid_drop_target():
            self._transition(MissionPhase.ALIGN_DROP_TARGET, "drop target detected")
            return
        if self._state_elapsed() > self.search_timeout:
            self._transition(MissionPhase.ABORT, "drop target search timeout")

    def _run_align_drop_target(self) -> None:
        """目标：用视觉误差闭环对准投放目标。

        输入：
        - DropTarget.x_error/y_error/confidence。

        输出：
        - /control/velocity_setpoint。

        教学重点：
        目标丢失时不能继续乱飞；置信度低时不能对准；速度必须限幅；
        误差足够小还要保持一段时间，才能进入投放。
        """

        if not self._valid_drop_target():
            # 目标丢失或置信度太低时先停住，避免“凭空继续飞”。
            self._publish_velocity(0.0, 0.0, 0.0)
            if self.target_missing_since is None:
                self.target_missing_since = self._now()
            elif self._now() - self.target_missing_since > self.target_lost_timeout:
                self._transition(MissionPhase.ABORT, "drop target lost during alignment")
            return

        self.target_missing_since = None
        assert self.drop_target is not None

        # 简化视觉伺服：图像纵向误差控制前后速度 vx，
        # 图像横向误差控制左右速度 vy。真实项目需要严格确认坐标系。
        vx = clamp(
            self.align_ky * self.drop_target.y_error,
            -self.max_align_speed,
            self.max_align_speed,
        )
        vy = clamp(
            self.align_kx * self.drop_target.x_error,
            -self.max_align_speed,
            self.max_align_speed,
        )

        centered = (
            abs(self.drop_target.x_error) < self.target_center_threshold
            and abs(self.drop_target.y_error) < self.target_center_threshold
            and self.drop_target.confidence > self.target_confidence_threshold
        )

        if centered:
            # 居中后不立刻投放，而是先保持 target_center_hold_time 秒。
            # 这样能避免因为一帧误检或抖动造成误投。
            self._publish_velocity(0.0, 0.0, 0.0)
            if self.centered_since is None:
                self.centered_since = self._now()
            elif self._now() - self.centered_since >= self.target_center_hold_time:
                rospy.loginfo(
                    f"[CONTROL] Target centered for {self.target_center_hold_time:.1f}s"
                )
                self._transition(MissionPhase.DROP_BOTTLE_1, "drop target aligned")
        else:
            self.centered_since = None
            self._publish_velocity(vx, vy, 0.0)
            rospy.loginfo(f"[CONTROL] Aligning target vx={vx:.2f} vy={vy:.2f}")

    def _run_drop_bottle_1(self) -> None:
        """目标：投放第 1 瓶水。

        mission_node 只发布投放命令；是否真的释放成功由 drop_control_node
        通过 /drop/status 回报。
        """

        self._publish_velocity(0.0, 0.0, 0.0)
        if not self.drop_1_command_sent:
            self._publish_drop_command(1)
            self.drop_1_command_sent = True
        if self.drop_status is not None and self.drop_status.bottle_1_released:
            self._transition(MissionPhase.DROP_BOTTLE_2, "bottle 1 released")

    def _run_drop_bottle_2(self) -> None:
        """目标：投放第 2 瓶水。

        教学版简化为：第 1 瓶成功后等待 second_bottle_delay，再投第 2 瓶。
        真实比赛中，第 2 瓶通常也应重新搜索和对准目标。
        """

        self._publish_velocity(0.0, 0.0, 0.0)
        waited = self.drop_2_wait_start is not None and (
            self._now() - self.drop_2_wait_start >= self.second_bottle_delay
        )
        if waited and not self.drop_2_command_sent:
            self._publish_drop_command(2)
            self.drop_2_command_sent = True
        if self.drop_status is not None and self.drop_status.bottle_2_released:
            self._transition(MissionPhase.GO_TO_RECON_ZONE, "bottle 2 released")

    def _run_go_to_recon_zone(self) -> None:
        """目标：飞到侦察区，准备识别危险品标识。"""

        self._publish_position(self.recon_zone_x, self.recon_zone_y, self.flight_height)
        if self._arrived(self.recon_zone_x, self.recon_zone_y, self.flight_height):
            self._transition(MissionPhase.SEARCH_RECON_TARGET, "arrived at recon zone")

    def _run_search_recon_target(self) -> None:
        """目标：等待至少一个高置信度侦察结果。

        真正记录结果的逻辑在 _on_recon_target()，因为识别结果是 topic
        异步到达的。
        """

        self._publish_position(self.recon_zone_x, self.recon_zone_y, self.flight_height)
        if self.accepted_recon_targets:
            self._transition(MissionPhase.RECORD_RECON_RESULT, "high-confidence recon result found")
            return
        if self._state_elapsed() > self.recon_timeout:
            self._transition(MissionPhase.ABORT, "recon target search timeout")

    def _run_record_recon_result(self) -> None:
        """目标：把已接受的侦察结果打印成任务证据，然后返航。"""

        if not self.recon_reported:
            for label, confidence in sorted(self.accepted_recon_targets.items()):
                rospy.loginfo(f"[RECON] Recorded result: {label} confidence={confidence:.2f}")
            self.recon_reported = True
        self._transition(MissionPhase.RETURN_HOME, "recon result recorded")

    def _run_return_home(self) -> None:
        """目标：返回起点上方，而不是直接降落。

        先飞回 home_x/home_y/flight_height，再进入 LANDING，逻辑更清楚，
        也更接近真实任务中的返航-降落两阶段流程。
        """

        self._publish_position(self.home_x, self.home_y, self.flight_height)
        if self._arrived(self.home_x, self.home_y, self.flight_height):
            self._transition(MissionPhase.LANDING, "home reached")

    def _run_landing(self) -> None:
        """目标：发布 z=0 的位置目标，等待仿真无人机降落完成。"""

        self._publish_position(self.home_x, self.home_y, 0.0)
        landed = self.drone_state is not None and (
            self.drone_state.landed or self.drone_state.z <= self.landing_tolerance
        )
        if landed:
            self._transition(MissionPhase.FINISHED, "mission completed successfully")
            rospy.loginfo("[MISSION] Mission completed successfully")

    def _valid_drop_target(self) -> bool:
        """判断视觉目标是否足够可信，可用于搜索或对准。"""

        return (
            self.drop_target is not None
            and self.drop_target.detected
            and self.drop_target.confidence > self.target_confidence_threshold
        )

    def _arrived(self, x: float, y: float, z: float) -> bool:
        """判断无人机是否到达目标点。

        这里故意使用简单距离阈值，方便初学者理解。真实飞行还需要考虑速度、
        姿态、定位质量和保持时间。
        """

        if self.drone_state is None:
            return False
        return (
            distance_3d(self.drone_state.x, self.drone_state.y, self.drone_state.z, x, y, z)
            <= self.position_tolerance
        )

    def _publish_position(self, x: float, y: float, z: float) -> None:
        msg = Point()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        self.position_pub.publish(msg)

    def _publish_velocity(self, vx: float, vy: float, vz: float) -> None:
        msg = Vector3()
        msg.x = float(vx)
        msg.y = float(vy)
        msg.z = float(vz)
        self.velocity_pub.publish(msg)

    def _publish_drop_command(self, bottle_id: int) -> None:
        msg = DropCommand()
        msg.bottle_id = bottle_id
        msg.release = True
        self.drop_command_pub.publish(msg)
        rospy.loginfo(f"[MISSION] Drop command sent for bottle {bottle_id}")

    def _publish_mission_state(self) -> None:
        """持续发布当前状态，让调试节点、日志节点和安全节点都能观察任务进度。"""

        msg = MissionState()
        msg.state = self.state.value
        msg.active = is_active_state(self.state)
        msg.elapsed_time = float(self._mission_elapsed())
        msg.detail = self.detail
        self.mission_pub.publish(msg)


def main() -> None:
    rospy.init_node("mission_node")
    MissionNode()
    rospy.spin()


if __name__ == "__main__":
    main()

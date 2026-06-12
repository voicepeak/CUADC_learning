"""CUADC 教学任务状态机节点，ROS1/rospy 版本。

阅读方法：

1. 先看 ``MissionPhase`` 中有哪些状态。
2. 再看 ``_run_state()``，理解状态名如何分发到具体函数。
3. 最后逐个看 ``_run_*`` 函数，每个函数都对应一个明确任务目标。

完整触发链路：

1. ``roslaunch tutor_demo.launch`` 启动所有节点和参数。
2. ``mission_node`` 启动后停在 ``IDLE``，只持续发布 ``/mission/state``。
3. 用户调用 ``rosservice call /mission/start "{}"``。
4. ``_handle_start()`` 接受启动请求，清空上一轮临时状态，然后切到 ``PRECHECK``。
5. ``rospy.Timer`` 每 0.2 秒调用一次 ``_on_timer()``。
6. 每个 timer tick 都按固定顺序执行：
   ``_handle_safety()`` -> ``_run_state()`` -> ``_publish_mission_state()``。
7. ``_run_state()`` 根据当前 ``MissionPhase`` 调用对应的 ``_run_*`` 函数。
8. 每个 ``_run_*`` 函数负责一段任务：发布控制输出、检查输入 topic、满足条件后
   调用 ``_transition()`` 进入下一状态。
9. 任务正常结束进入 ``FINISHED``；人工中止或严重异常进入 ``ABORT``。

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
        # 1. 参数区：先从 YAML / 参数服务器读取任务坐标、阈值、超时时间和控制增益。
        # 后续状态函数只使用 self.xxx，不直接访问 rospy 参数，方便集中检查。
        self._read_parameters()

        # 2. 任务主状态：state 是当前阶段；state_enter_time 用于计算该状态持续时间；
        # mission_start_time 用于计算整场任务耗时；detail 会发布到 /mission/state。
        self.state = MissionPhase.IDLE
        self.state_enter_time = self._now()
        self.mission_start_time: Optional[float] = None
        self.detail = "waiting for /mission/start"

        # 3. 输入缓存：ROS topic 是异步到达的。回调函数只把最新消息存起来，
        # 真正的决策统一放在 timer 驱动的状态机里做，避免流程分散。
        self.drone_state: Optional[DroneState] = None
        self.drop_target: Optional[DropTarget] = None
        self.drop_status: Optional[DropStatus] = None
        self.safety_status: Optional[SafetyStatus] = None

        # 4. 阶段内部临时变量：这些变量不是全局任务目标，而是某些状态内部需要
        # 记住的“小记忆”，例如目标居中多久、投放命令是否已经发过。
        self.centered_since: Optional[float] = None
        self.target_missing_since: Optional[float] = None
        self.drop_1_command_sent = False
        self.drop_2_command_sent = False
        self.drop_2_wait_start: Optional[float] = None
        self.accepted_recon_targets: Dict[str, float] = {}
        self.recon_reported = False

        # 5. ROS 输出接口：mission_node 对外只发布任务状态、位置目标、速度目标、
        # 投放命令。它不直接修改无人机位置，也不直接修改投放机构状态。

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

        # 6. ROS 输入接口：每个 Subscriber 都只负责接收一种外部事实。
        # 这些事实会在 _run_* 状态函数中被读取并转化为状态切换条件。

        # 输入：任务状态机需要知道无人机、视觉、安全和投放机构的最新状态。
        rospy.Subscriber("/drone/state", DroneState, self._on_drone_state, queue_size=10)
        rospy.Subscriber("/vision/drop_target", DropTarget, self._on_drop_target, queue_size=10)
        rospy.Subscriber(
            "/vision/recon_targets", ReconTarget, self._on_recon_target, queue_size=10
        )
        rospy.Subscriber("/safety/status", SafetyStatus, self._on_safety_status, queue_size=10)
        rospy.Subscriber("/drop/status", DropStatus, self._on_drop_status, queue_size=10)

        # 7. ROS 服务接口：开始和中止是“一次性命令”，所以用 service。
        # /mission/start 是任务触发入口；/mission/abort 是人工安全入口。
        rospy.Service("/mission/start", StartMission, self._handle_start)
        rospy.Service("/mission/abort", AbortMission, self._handle_abort)

        # 8. 主循环入口：所有任务决策都由这个 timer 周期性触发。
        # 这样状态机的执行节奏稳定，也便于学生从 _on_timer() 顺着读完整流程。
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
            # 参数命名约定：YAML 中放在 mission_node: 下，代码中用 ~name 读取私有参数。
            # 如果 launch 没加载 YAML，就使用 defaults 中的教学默认值。
            setattr(self, name, float(rospy.get_param(f"~{name}", default)))

    def _now(self) -> float:
        """返回 ROS 时间秒数。

        使用 ROS 时间而不是 time.time()，是为了以后接入 rosbag 回放或仿真时间时
        仍然保持一致。
        """

        return rospy.Time.now().to_sec()

    def _state_elapsed(self) -> float:
        """当前状态已经运行了多少秒。

        搜索超时、对准保持时间、解锁等待时间都依赖这个 helper。
        """

        return self._now() - self.state_enter_time

    def _mission_elapsed(self) -> float:
        """整场任务已经运行了多少秒。

        任务还没启动时返回 0，避免 /mission/state 中出现无意义的负数或空值。
        """

        if self.mission_start_time is None:
            return 0.0
        return self._now() - self.mission_start_time

    def _on_drone_state(self, msg: DroneState) -> None:
        """缓存 /drone/state。

        这个消息由 sim_drone_node 发布，任务节点用它判断是否到达目标点、是否降落。
        """

        self.drone_state = msg

    def _on_drop_target(self, msg: DropTarget) -> None:
        """缓存 /vision/drop_target。

        搜索投放目标和视觉对准阶段都会读取这个缓存。
        """

        self.drop_target = msg

    def _on_drop_status(self, msg: DropStatus) -> None:
        """缓存 /drop/status。

        投放状态由 drop_control_node 回报，任务节点根据它确认瓶子是否释放成功。
        """

        self.drop_status = msg

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        """缓存 /safety/status。

        每个 timer tick 开头都会调用 _handle_safety() 检查这个缓存。
        """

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

        # PRECHECK 等待 /drone/state 的原因：没有无人机状态，就无法知道系统是否在线、
        # 后续也无法判断是否到达起飞高度或任务点。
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

        # 搜索阶段不移动，只保持在投放区上方等待视觉输入。
        # 一旦视觉结果可信，就交给 ALIGN_DROP_TARGET 做闭环对准。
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

        # 投放命令只发一次。后续是否成功，看 /drop/status，而不是反复发布命令。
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

        # 第二瓶延迟投放是教学简化：让学生看到“等待条件”和“机构反馈”两件事。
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

        # accepted_recon_targets 在 _on_recon_target() 中异步填充。
        # 这里的状态函数只检查“是否已经收到可信结果”。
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
        """发布位置 setpoint。

        sim_drone_node 订阅这个 topic 后，会逐步把 /drone/state 推向该目标点。
        """

        msg = Point()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        self.position_pub.publish(msg)

    def _publish_velocity(self, vx: float, vy: float, vz: float) -> None:
        """发布速度 setpoint。

        只在视觉对准阶段使用。退出对准、完成任务或中止任务时会发布 0 速度。
        """

        msg = Vector3()
        msg.x = float(vx)
        msg.y = float(vy)
        msg.z = float(vz)
        self.velocity_pub.publish(msg)

    def _publish_drop_command(self, bottle_id: int) -> None:
        """发布投放命令。

        bottle_id 表示第几瓶；release=True 表示执行释放动作。真实机构接入时，
        这里可以对应到舵机、GPIO、PWM 或下位机串口命令。
        """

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
    """ROS 节点入口。

    init_node 注册节点名；MissionNode() 完成参数、topic、service、timer 初始化；
    spin() 让 rospy 持续处理回调。
    """

    rospy.init_node("mission_node")
    MissionNode()
    rospy.spin()


if __name__ == "__main__":
    main()

"""任务状态枚举。

状态机只保存任务级流程，不处理真实飞控姿态环或电机控制。
"""

from enum import Enum


class MissionPhase(str, Enum):
    """CUADC 教学任务的所有阶段。

    这些状态按正常任务顺序排列。每个状态都应当回答三个问题：
    1. 当前阶段要完成什么任务目标。
    2. 当前阶段依赖哪些 topic/service 输入。
    3. 满足什么条件后进入下一状态，异常时进入 RETURN_HOME 或 ABORT。
    """

    # 等待启动。程序已经运行，但还没有收到 /mission/start。
    IDLE = "IDLE"

    # 起飞前检查。确认 /drone/state 存在，且 /safety/status 正常。
    PRECHECK = "PRECHECK"

    # 模拟解锁。教学版不调用真实 MAVROS arming，只保留任务步骤。
    ARMING = "ARMING"

    # 起飞。发布 home_x/home_y/flight_height 位置目标。
    TAKEOFF = "TAKEOFF"

    # 飞到投放区。发布 drop_zone_x/drop_zone_y/flight_height 位置目标。
    GO_TO_DROP_ZONE = "GO_TO_DROP_ZONE"

    # 搜索投放目标。等待 /vision/drop_target 给出可信检测。
    SEARCH_DROP_TARGET = "SEARCH_DROP_TARGET"

    # 视觉闭环对准。根据 x_error/y_error 发布速度目标。
    ALIGN_DROP_TARGET = "ALIGN_DROP_TARGET"

    # 发送第 1 瓶投放命令，并等待 /drop/status 确认。
    DROP_BOTTLE_1 = "DROP_BOTTLE_1"

    # 延迟后发送第 2 瓶投放命令，并等待 /drop/status 确认。
    DROP_BOTTLE_2 = "DROP_BOTTLE_2"

    # 飞到侦察区。发布 recon_zone_x/recon_zone_y/flight_height 位置目标。
    GO_TO_RECON_ZONE = "GO_TO_RECON_ZONE"

    # 搜索侦察目标。等待 /vision/recon_targets 给出高置信度结果。
    SEARCH_RECON_TARGET = "SEARCH_RECON_TARGET"

    # 记录侦察结果。把已接受的目标写入日志输出，然后准备返航。
    RECORD_RECON_RESULT = "RECORD_RECON_RESULT"

    # 返航。先回到 home_x/home_y/flight_height，而不是直接降落。
    RETURN_HOME = "RETURN_HOME"

    # 降落。发布 z=0 位置目标，等待无人机落地。
    LANDING = "LANDING"

    # 正常结束。任务已经完成，不再发布新的任务动作。
    FINISHED = "FINISHED"

    # 异常或人工中止。任务停止，速度目标归零。
    ABORT = "ABORT"


# 终止状态：这些状态不再代表一场“正在执行”的任务。
TERMINAL_STATES = {
    MissionPhase.IDLE,
    MissionPhase.FINISHED,
    MissionPhase.ABORT,
}

# 活跃状态：除 IDLE / FINISHED / ABORT 以外，都是任务执行中。
ACTIVE_STATES = set(MissionPhase) - TERMINAL_STATES


def is_active_state(state: MissionPhase) -> bool:
    """判断状态是否属于一次正在执行的任务。

    safety_monitor_node 用这个信息判断任务是否开始计时；
    logger_node 和 control_debug_node 也可以用它区分待机、执行和结束。
    """

    return state in ACTIVE_STATES

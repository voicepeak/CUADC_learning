"""任务状态枚举。

状态机只保存任务级流程，不处理真实飞控姿态环或电机控制。
"""

from enum import Enum


class MissionPhase(str, Enum):
    """CUADC 教学任务的所有阶段。"""

    IDLE = "IDLE"
    PRECHECK = "PRECHECK"
    ARMING = "ARMING"
    TAKEOFF = "TAKEOFF"
    GO_TO_DROP_ZONE = "GO_TO_DROP_ZONE"
    SEARCH_DROP_TARGET = "SEARCH_DROP_TARGET"
    ALIGN_DROP_TARGET = "ALIGN_DROP_TARGET"
    DROP_BOTTLE_1 = "DROP_BOTTLE_1"
    DROP_BOTTLE_2 = "DROP_BOTTLE_2"
    GO_TO_RECON_ZONE = "GO_TO_RECON_ZONE"
    SEARCH_RECON_TARGET = "SEARCH_RECON_TARGET"
    RECORD_RECON_RESULT = "RECORD_RECON_RESULT"
    RETURN_HOME = "RETURN_HOME"
    LANDING = "LANDING"
    FINISHED = "FINISHED"
    ABORT = "ABORT"


TERMINAL_STATES = {
    MissionPhase.IDLE,
    MissionPhase.FINISHED,
    MissionPhase.ABORT,
}

ACTIVE_STATES = set(MissionPhase) - TERMINAL_STATES


def is_active_state(state: MissionPhase) -> bool:
    """判断状态是否属于一次正在执行的任务。"""

    return state in ACTIVE_STATES

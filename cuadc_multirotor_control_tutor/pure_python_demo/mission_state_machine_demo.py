"""无 ROS 环境可运行的 CUADC 任务状态机演示。

这个脚本故意保持线性、短小，帮助初学者先理解状态流转，再阅读
ROS1 版本的 mission_node.py。
"""

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional


class MissionPhase(str, Enum):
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


@dataclass
class DemoContext:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    battery: float = 100.0
    bottle_1_released: bool = False
    bottle_2_released: bool = False
    recon_results: Optional[List[str]] = None

    def __post_init__(self) -> None:
        if self.recon_results is None:
            self.recon_results = []


class MissionDemo:
    """最小任务状态机演示。"""

    def __init__(self) -> None:
        self.state = MissionPhase.IDLE
        self.ctx = DemoContext()

    def transition(self, next_state: MissionPhase, reason: str = "") -> None:
        suffix = f" ({reason})" if reason else ""
        print(f"[MISSION] {self.state.value} -> {next_state.value}{suffix}")
        self.state = next_state

    def run(self) -> None:
        print("[MISSION] Waiting for start command")
        self.transition(MissionPhase.PRECHECK, "start command received")
        self.precheck()
        self.arming()
        self.takeoff()
        self.go_to_drop_zone()
        self.search_drop_target()
        self.align_drop_target()
        self.drop_bottle_1()
        self.drop_bottle_2()
        self.go_to_recon_zone()
        self.search_recon_target()
        self.record_recon_result()
        self.return_home()
        self.landing()
        self.transition(MissionPhase.FINISHED, "mission completed successfully")

    def precheck(self) -> None:
        if self.ctx.battery < 20.0:
            self.transition(MissionPhase.ABORT, "battery too low")
            raise SystemExit(1)
        print("[MISSION] PRECHECK passed")
        self.transition(MissionPhase.ARMING)

    def arming(self) -> None:
        print("[MISSION] Vehicle armed in simulation")
        self.transition(MissionPhase.TAKEOFF)

    def takeoff(self) -> None:
        self.ctx.z = 2.5
        print("[DRONE] Moving to z=2.5")
        self.transition(MissionPhase.GO_TO_DROP_ZONE)

    def go_to_drop_zone(self) -> None:
        self.ctx.x = 30.0
        self.ctx.y = 0.0
        print("[DRONE] Moving to x=30.0 y=0.0 z=2.5")
        self.transition(MissionPhase.SEARCH_DROP_TARGET)

    def search_drop_target(self) -> None:
        print("[VISION] Drop target detected err=(0.04, -0.02) confidence=0.91")
        self.transition(MissionPhase.ALIGN_DROP_TARGET)

    def align_drop_target(self) -> None:
        print("[CONTROL] Aligning target vx=-0.01 vy=0.02")
        print("[CONTROL] Target centered for 1.0s")
        self.transition(MissionPhase.DROP_BOTTLE_1)

    def drop_bottle_1(self) -> None:
        self.ctx.bottle_1_released = True
        print("[DROP] Bottle 1 released successfully")
        self.transition(MissionPhase.DROP_BOTTLE_2)

    def drop_bottle_2(self) -> None:
        self.ctx.bottle_2_released = True
        print("[DROP] Bottle 2 released successfully")
        self.transition(MissionPhase.GO_TO_RECON_ZONE)

    def go_to_recon_zone(self) -> None:
        self.ctx.x = 55.0
        print("[DRONE] Moving to x=55.0 y=0.0 z=2.5")
        self.transition(MissionPhase.SEARCH_RECON_TARGET)

    def search_recon_target(self) -> None:
        samples = [("flammable", 0.92), ("corrosive", 0.87), ("toxic", 0.63)]
        for label, confidence in samples:
            if confidence > 0.8:
                print(f"[RECON] Accepted target: {label} confidence={confidence:.2f}")
                self.ctx.recon_results.append(label)
            else:
                print(f"[RECON] Ignored target: {label} confidence={confidence:.2f}")
        self.transition(MissionPhase.RECORD_RECON_RESULT)

    def record_recon_result(self) -> None:
        print(f"[RECON] Recorded high-confidence results: {', '.join(self.ctx.recon_results)}")
        self.transition(MissionPhase.RETURN_HOME)

    def return_home(self) -> None:
        self.ctx.x = 0.0
        self.ctx.y = 0.0
        print("[DRONE] Returning home")
        self.transition(MissionPhase.LANDING)

    def landing(self) -> None:
        self.ctx.z = 0.0
        print("[DRONE] Landing")


if __name__ == "__main__":
    MissionDemo().run()

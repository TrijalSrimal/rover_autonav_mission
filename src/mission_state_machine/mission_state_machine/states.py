"""Mission state and transition definitions for AutoNav."""

from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Callable, List, Optional
import time


class MissionState(Enum):
    IDLE = auto()
    NAVIGATE = auto()
    SEARCH = auto()
    SIGNAL = auto()
    RECOVER = auto()
    CHECK_NEXT = auto()
    COMPLETE = auto()
    EMERGENCY_STOP = auto()


class StateResult(Enum):
    RUNNING = auto()
    SUCCESS = auto()
    FAILURE = auto()
    PREEMPTED = auto()


class DetectionType(Enum):
    NONE = auto()
    ARUCO_MARKER = auto()
    MALLET = auto()
    WATER_BOTTLE = auto()
    UNKNOWN_OBJECT = auto()


@dataclass
class Waypoint:
    id: int
    latitude: float
    longitude: float
    name: str = ""
    search_radius: float = 3.0
    search_timeout: float = 60.0
    visited: bool = False
    detection: DetectionType = DetectionType.NONE

    def __repr__(self) -> str:
        status = "✓" if self.visited else "○"
        return f"WP{self.id}[{status}] ({self.latitude:.6f}, {self.longitude:.6f}) {self.name}"


@dataclass
class MissionContext:
    waypoints: List[Waypoint] = field(default_factory=list)
    current_waypoint_idx: int = 0

    current_detection: DetectionType = DetectionType.NONE
    last_detection: DetectionType = DetectionType.NONE
    total_detections: int = 0

    mission_start_time: float = 0.0
    state_start_time: float = 0.0
    search_start_time: float = 0.0

    consecutive_failures: int = 0
    max_failures: int = 3
    recovery_delay: float = 3.0

    mission_timeout: float = 3600.0
    signal_duration: float = 5.0

    emergency_stop: bool = False
    mission_complete: bool = False

    @property
    def current_waypoint(self) -> Optional[Waypoint]:
        if 0 <= self.current_waypoint_idx < len(self.waypoints):
            return self.waypoints[self.current_waypoint_idx]
        return None

    @property
    def waypoints_remaining(self) -> int:
        return sum(1 for wp in self.waypoints if not wp.visited)

    @property
    def mission_elapsed(self) -> float:
        if self.mission_start_time > 0:
            return time.time() - self.mission_start_time
        return 0.0

    def advance_waypoint(self) -> bool:
        if self.current_waypoint:
            self.current_waypoint.visited = True
        self.current_waypoint_idx += 1
        self.consecutive_failures = 0
        self.current_detection = DetectionType.NONE
        return self.current_waypoint_idx < len(self.waypoints)

    def record_detection(self, detection_type: DetectionType) -> None:
        if detection_type == DetectionType.NONE:
            self.current_detection = DetectionType.NONE
            return

        is_new_detection = detection_type != self.current_detection
        self.current_detection = detection_type
        self.last_detection = detection_type

        if is_new_detection:
            self.total_detections += 1
            if self.current_waypoint:
                self.current_waypoint.detection = detection_type

    def reset_for_state(self, preserve_detection: bool = False) -> None:
        self.state_start_time = time.time()
        if not preserve_detection:
            self.current_detection = DetectionType.NONE


class StateTransition:
    def __init__(
        self,
        from_state: MissionState,
        to_state: MissionState,
        condition: Callable[[MissionContext], bool],
        name: str = "",
    ):
        self.from_state = from_state
        self.to_state = to_state
        self.condition = condition
        self.name = name

    def check(self, context: MissionContext) -> bool:
        return self.condition(context)


def define_transitions() -> List[StateTransition]:
    """Mission transition table.

    Transitions requiring motion settle (e.g., NAVIGATE->SEARCH and SEARCH->SIGNAL)
    are handled explicitly in mission_node execution logic.
    """
    emergency_states = [
        MissionState.IDLE,
        MissionState.NAVIGATE,
        MissionState.SEARCH,
        MissionState.SIGNAL,
        MissionState.RECOVER,
        MissionState.CHECK_NEXT,
        MissionState.COMPLETE,
    ]

    transitions: List[StateTransition] = [
        StateTransition(
            MissionState.IDLE,
            MissionState.NAVIGATE,
            lambda ctx: ctx.mission_start_time > 0 and not ctx.emergency_stop,
            "start_mission",
        ),
        StateTransition(
            MissionState.NAVIGATE,
            MissionState.SEARCH,
            lambda ctx: False,
            "waypoint_reached",
        ),
        StateTransition(
            MissionState.NAVIGATE,
            MissionState.RECOVER,
            lambda ctx: False,
            "nav_failed",
        ),
        StateTransition(
            MissionState.SEARCH,
            MissionState.SIGNAL,
            lambda ctx: False,
            "object_detected",
        ),
        StateTransition(
            MissionState.SEARCH,
            MissionState.CHECK_NEXT,
            lambda ctx: (time.time() - ctx.search_start_time)
            > (ctx.current_waypoint.search_timeout if ctx.current_waypoint else 60),
            "search_timeout",
        ),
        StateTransition(
            MissionState.SIGNAL,
            MissionState.CHECK_NEXT,
            lambda ctx: (time.time() - ctx.state_start_time) > ctx.signal_duration,
            "signal_complete",
        ),
        StateTransition(
            MissionState.RECOVER,
            MissionState.NAVIGATE,
            lambda ctx: False,
            "retry_navigation",
        ),
        StateTransition(
            MissionState.RECOVER,
            MissionState.CHECK_NEXT,
            lambda ctx: False,
            "skip_waypoint",
        ),
        StateTransition(
            MissionState.CHECK_NEXT,
            MissionState.NAVIGATE,
            lambda ctx: ctx.waypoints_remaining > 0,
            "more_waypoints",
        ),
        StateTransition(
            MissionState.CHECK_NEXT,
            MissionState.COMPLETE,
            lambda ctx: ctx.waypoints_remaining == 0,
            "all_done",
        ),
    ]

    for state in emergency_states:
        transitions.append(
            StateTransition(
                state,
                MissionState.EMERGENCY_STOP,
                lambda ctx: ctx.emergency_stop,
                "emergency_stop",
            )
        )

    return transitions

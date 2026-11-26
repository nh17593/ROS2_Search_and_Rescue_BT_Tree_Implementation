"""State shared by a robot's subscriptions and its Behavior Tree leaves."""

from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Tuple

from .algorithms import ReportRecord


@dataclass
class MissionState:
    robot_id: str
    mission_id: str
    canonical_report: Optional[ReportRecord] = None
    canonical_message: Any = None
    local_detection: Any = None
    approach_pose: Optional[Tuple[float, float, float]] = None
    failed_approaches: list = field(default_factory=list)
    map_message: Any = None
    arrivals: Dict[str, Any] = field(default_factory=dict)
    mission_complete: bool = False
    exploration_requested: bool = False
    arrival_published: bool = False
    response_retry_after_ns: int = 0


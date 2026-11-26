"""Pure functions used by the ROS behaviors and by unit tests.

Keeping policy here makes important choices (report arbitration, partitioning and
approach geometry) deterministic and testable without Gazebo.
"""

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin
from typing import Callable, Iterable, Optional, Sequence, Tuple


@dataclass(frozen=True)
class ReportRecord:
    mission_id: str
    reporter_id: str
    stamp_nanoseconds: int
    x: float
    y: float
    confidence: float = 0.0


def report_from_msg(msg) -> ReportRecord:
    stamp = msg.header.stamp
    return ReportRecord(
        mission_id=msg.mission_id,
        reporter_id=msg.reporter_id,
        stamp_nanoseconds=int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec),
        x=float(msg.position.x),
        y=float(msg.position.y),
        confidence=float(msg.confidence),
    )


def choose_canonical_report(
    current: Optional[ReportRecord], candidate: ReportRecord, consistency_radius: float
) -> ReportRecord:
    """Choose one report identically on both robots.

    Reports from another mission or reports far from the first estimate are ignored.
    For consistent reports, the earlier stamp wins; robot id breaks exact ties.
    """
    if current is None:
        return candidate
    if candidate.mission_id != current.mission_id:
        return current
    if hypot(candidate.x - current.x, candidate.y - current.y) > consistency_radius:
        return current
    return min(current, candidate, key=lambda r: (r.stamp_nanoseconds, r.reporter_id))


def world_to_grid(x: float, y: float, origin_x: float, origin_y: float, resolution: float):
    return int((x - origin_x) // resolution), int((y - origin_y) // resolution)


def choose_approach_pose(
    victim_xy: Tuple[float, float],
    robot_id: str,
    is_free: Callable[[float, float], bool],
    radii: Sequence[float] = (1.0, 1.2, 0.75),
    sample_count: int = 16,
) -> Optional[Tuple[float, float, float]]:
    """Select a collision-free pose on a ring around the victim.

    Robot 1 starts at angle 0 and Robot 2 at pi, which separates the robots. The
    scan alternates around that preferred angle and tries multiple radii. Returned
    yaw faces the victim. The 1.2 m maximum preserves 0.8 m of localization-error
    margin inside the 2 m success threshold.
    """
    preferred = 0.0 if robot_id.endswith("1") else pi
    offsets = [0]
    for step in range(1, sample_count // 2 + 1):
        offsets.extend((step, -step))
    for radius in radii:
        for step in offsets[:sample_count]:
            angle = preferred + step * 2.0 * pi / sample_count
            x = victim_xy[0] + radius * cos(angle)
            y = victim_xy[1] + radius * sin(angle)
            if is_free(x, y):
                return x, y, atan2(victim_xy[1] - y, victim_xy[0] - x)
    return None


def partition_cells(
    data: Iterable[int], width: int, height: int, origin_x: float,
    resolution: float, split_x: float, overlap: float, keep_left: bool,
):
    """Mask the peer sector as occupied while retaining a shared overlap band."""
    result = list(data)
    boundary = split_x + overlap if keep_left else split_x - overlap
    for row in range(height):
        for col in range(width):
            x = origin_x + (col + 0.5) * resolution
            outside = x > boundary if keep_left else x < boundary
            if outside:
                result[row * width + col] = 100
    return result


def exploration_partition_keep_left(robot_id: str, assisting: bool) -> bool:
    """Select the assigned sector, or the peer sector after local completion."""
    assigned_left = robot_id.endswith("1")
    return not assigned_left if assisting else assigned_left


def within_threshold(robot_xy, victim_xy, threshold: float = 2.0) -> bool:
    return hypot(robot_xy[0] - victim_xy[0], robot_xy[1] - victim_xy[1]) <= threshold


def response_retry_ready(now_nanoseconds: int, retry_after_nanoseconds: int) -> bool:
    """Return true at or after the retry deadline."""
    return now_nanoseconds >= retry_after_nanoseconds


def transform_fallback_allowed(
    image_nanoseconds: int,
    transform_nanoseconds: int,
    max_age_seconds: float,
) -> bool:
    """Accept a pre-inference TF snapshot only when it is close to the image.

    SLAM's map->odom transform can lag a camera message slightly, making an exact
    timestamp query fail with future extrapolation. A bounded snapshot avoids
    transforming the image with the robot pose after slow neural inference.
    """
    if image_nanoseconds <= 0 or transform_nanoseconds <= 0 or max_age_seconds < 0.0:
        return False
    difference_ns = abs(image_nanoseconds - transform_nanoseconds)
    return difference_ns <= int(max_age_seconds * 1_000_000_000)


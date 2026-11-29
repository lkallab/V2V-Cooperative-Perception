from dataclasses import dataclass
from math import cos, sin


@dataclass(frozen=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float = 0.0

    def local_to_world(self, x_m: float, y_m: float) -> tuple[float, float]:
        c, s = cos(self.yaw_rad), sin(self.yaw_rad)
        return (self.x_m + c * x_m - s * y_m,
                self.y_m + s * x_m + c * y_m)
    def world_to_local(self, x_m: float, y_m: float) -> tuple[float, float]:
        dx = x_m - self.x_m
        dy = y_m - self.y_m
        c, s = cos(self.yaw_rad), sin(self.yaw_rad)

        return (
            c * dx + s * dy,
            -s * dx + c * dy
        )


@dataclass
class Vehicle:
    vehicle_id: str
    pose: Pose2D

    def update_pose(self, new_pose: Pose2D) -> None:
        self.pose = new_pose


@dataclass(frozen=True)
class Detection:
    object_id: str  # Phase 1 oracle ID; replace with association later
    x_m: float
    y_m: float
    confidence: float
    observed_at_s: float

    def __post_init__(self):
        if not 0 <= self.confidence <= 1:
            raise ValueError("confidence must be in [0, 1]")


@dataclass(frozen=True)
class PerceptionMessage:
    sender_id: str
    sender_pose: Pose2D
    sent_at_s: float
    detections: tuple[Detection, ...]


@dataclass(frozen=True)
class WorldObservation:
    object_id: str
    x_m: float
    y_m: float
    confidence: float
    observed_at_s: float
    source_vehicle_id: str


def to_world(detection: Detection, pose: Pose2D, source_vehicle_id: str) -> WorldObservation:
    x, y = pose.local_to_world(detection.x_m, detection.y_m)
    return WorldObservation(detection.object_id, x, y, detection.confidence,
                            detection.observed_at_s, source_vehicle_id)

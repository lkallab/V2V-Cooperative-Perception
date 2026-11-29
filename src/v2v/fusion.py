from collections import defaultdict
from dataclasses import dataclass
from v2v.domain import Detection, PerceptionMessage, Pose2D, WorldObservation, to_world


@dataclass(frozen=True)
class FusedObject:
    object_id: str
    x_m: float
    y_m: float
    confidence: float
    source_vehicle_ids: tuple[str, ...]
    last_observed_at_s: float = 0.0

def fuse_observations(observations: list[WorldObservation], now_s: float,
    max_age_s: float = 0.5) -> dict[str, FusedObject]:
    """Simple weighted centroid by oracle ID. Not a probabilistic or learned sensor fusion model."""
    if max_age_s < 0:
        raise ValueError("max_age_s must be nonnegative")
    grouped = defaultdict(list)
    for obs in observations:
        age = now_s - obs.observed_at_s
        if 0 <= age <= max_age_s and obs.confidence > 0:
            grouped[obs.object_id].append(obs)
    output = {}
    for object_id, group in grouped.items():
        denom = sum(o.confidence for o in group)
        output[object_id] = FusedObject(
            object_id=object_id,
            x_m=sum(o.x_m * o.confidence for o in group) / denom,
            y_m=sum(o.y_m * o.confidence for o in group) / denom,
            confidence=max(o.confidence for o in group),  # heuristic, not calibrated
            source_vehicle_ids=tuple(
                sorted({o.source_vehicle_id for o in group})
            ),
            last_observed_at_s=max(
                o.observed_at_s for o in group
            ),
        )
    return output


def cooperative_scene(ego_id: str, ego_pose: Pose2D,
    local_detections: tuple[Detection, ...],
    messages: tuple[PerceptionMessage, ...],
    now_s: float, max_age_s: float = 0.5) -> dict[str, FusedObject]:
    observations = [to_world(d, ego_pose, ego_id) for d in local_detections]
    for message in messages:
        if message.sender_id == ego_id or message.sent_at_s > now_s:
            continue
        for detection in message.detections:
            # Reject detections timestamped after their own message was sent.
            if detection.observed_at_s <= message.sent_at_s:
                observations.append(to_world(detection, message.sender_pose, message.sender_id))
    return fuse_observations(observations, now_s, max_age_s)

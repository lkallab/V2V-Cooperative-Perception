from enum import Enum
from dataclasses import dataclass, field

from .fusion import FusedObject


class SceneObjectStatus(str, Enum):
    OBSERVED = "observed"
    RETAINED = "retained"


@dataclass
class SceneModel:
    owner_vehicle_id: str
    objects: dict[str, FusedObject] = field(default_factory=dict)
    retention_s: float = 0.5
    last_updated_at_s: float | None = None
    observed_object_ids: set[str] = field(default_factory=set)

    def __post_init__(self):
        if self.retention_s < 0:
            raise ValueError("retention_s must be nonnegative")

    def update_objects(
        self,
        fused_objects: dict[str, FusedObject],
        now_s: float = 0.0,
    ) -> None:

        self.observed_object_ids = set()
        updated = dict(self.objects)

        # Incorporate new observations without replacing
        # newer observations with older ones.
        for object_id, fused_object in fused_objects.items():
            existing = updated.get(object_id)

            if (
                existing is None
                or fused_object.last_observed_at_s
                >= existing.last_observed_at_s
            ):
                updated[object_id] = fused_object
                self.observed_object_ids.add(object_id)

        # Remove expired or future-dated observations.
        updated = {
            object_id: obj
            for object_id, obj in updated.items()
            if 0 <= now_s - obj.last_observed_at_s <= self.retention_s
        }

        self.objects = updated

        # Keep only IDs that still exist in the scene.
        self.observed_object_ids.intersection_update(
            self.objects.keys()
        )

        self.last_updated_at_s = now_s

    def get_object(
        self, object_id: str
    ) -> FusedObject | None:
        return self.objects.get(object_id)

    def get_object_status(
        self, object_id: str
    ) -> SceneObjectStatus | None:

        if object_id not in self.objects:
            return None

        if object_id in self.observed_object_ids:
            return SceneObjectStatus.OBSERVED

        return SceneObjectStatus.RETAINED


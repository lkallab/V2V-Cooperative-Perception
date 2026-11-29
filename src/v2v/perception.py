from dataclasses import dataclass

from .domain import (
    Vehicle,
    Detection,
    PerceptionMessage,
    WorldObservation,
)
from .fusion import fuse_observations
from .scene import SceneModel


@dataclass
class PerceptionEngine:
    vehicle: Vehicle
    scene: SceneModel

    def __post_init__(self):
        if self.vehicle.vehicle_id != self.scene.owner_vehicle_id:
            raise ValueError(
                "Scene model must belong to the engine's vehicle"
            )

    def process(
        self,
        local_detections: list[Detection],
        received_messages: list[PerceptionMessage],
        now_s: float,
    ) -> None:

        observations: list[WorldObservation] = []

        # Convert the vehicle's own detections.
        for detection in local_detections:
            x_world, y_world = self.vehicle.pose.local_to_world(
                detection.x_m,
                detection.y_m,
            )

            observations.append(
                WorldObservation(
                    object_id=detection.object_id,
                    x_m=x_world,
                    y_m=y_world,
                    confidence=detection.confidence,
                    observed_at_s=detection.observed_at_s,
                    source_vehicle_id=self.vehicle.vehicle_id,
                )
            )

        # Convert detections received from other vehicles.
        for message in received_messages:
            if message.sender_id == self.vehicle.vehicle_id:
                continue

            for detection in message.detections:
                x_world, y_world = message.sender_pose.local_to_world(
                    detection.x_m,
                    detection.y_m,
                )

                observations.append(
                    WorldObservation(
                        object_id=detection.object_id,
                        x_m=x_world,
                        y_m=y_world,
                        confidence=detection.confidence,
                        observed_at_s=detection.observed_at_s,
                        source_vehicle_id=message.sender_id,
                    )
                )

        # Combine local and remote observations.
        fused_objects = fuse_observations(
            observations,
            now_s=now_s,
        )

        # Update this vehicle's scene only.
        self.scene.update_objects(
            fused_objects,
            now_s=now_s,
        )

# Domain & Graph Model v0.1

## Entities
- Vehicle: id, world pose, own detections, received messages.
- Pose2D: x_m, y_m, yaw_rad. Vehicle local +x is forward, +y is left.
- Detection: object_id, x_m, y_m in source vehicle's local coordinates, confidence, observed_at_s.
- PerceptionMessage: sender_id, sender pose at observation, timestamp, list of detections.
- WorldObservation: object_id, world position, confidence, source_vehicle_id, observed_at_s.
- SceneModel: consolidated fresh observations keyed by tracked object ID.

## Typed graph (initial)
Nodes: Vehicle, Sensor, Detection, TrackedObject, PerceptionMessage.
Edges: VEHICLE_HAS_SENSOR, SENSOR_PRODUCES_DETECTION, DETECTION_REFERS_TO_OBJECT, VEHICLE_SENDS_MESSAGE, MESSAGE_CONTAINS_DETECTION, VEHICLE_RECEIVES_MESSAGE.

In implementation the relation `CAN_COMMUNICATE_WITH` is a dynamic directed Vehicle->Vehicle edge, subject to range/latency/dropout. `OBSERVES` is a timed edge. This is a domain graph, *not* yet a graph neural network.

## Data flow
Local detections -> coordinate transform -> local world observations
Peer detections -> message (with sending pose + timestamp) -> transform -> staleness gate -> world observations
local + peer world observations -> fuse by ID (prototype assumption) -> scene model -> metrics

## Coordinate transform
world_x = pose.x + cos(yaw)*local_x - sin(yaw)*local_y
world_y = pose.y + sin(yaw)*local_x + cos(yaw)*local_y

## Engineering principles
Keep domain independent of CARLA. Simulator adapter converts simulator output to our domain types. Use world timestamps rather than wall-clock time. Never use ground-truth object IDs in final perception evaluation, except for scoring/association baselines.

# V2V Cooperative Perception — Product Vision v0.1

## Problem
Autonomous vehicles have restricted visibility due to occlusion, range limitations, and transient sensor outages. Nearby vehicles may observe objects that the ego vehicle cannot.

## Vision
Build a decentralized, simulator-tested cooperative perception system that enables vehicles to exchange time-stamped, spatially aligned perception evidence and maintain awareness when local sensing is degraded.

## Scope: Phase 1 (minimal vertical slice)
- Two simulated vehicles, a third object, and a temporary visibility loss.
- Exchange detected object records (not yet LiDAR features).
- Track coordinate frames, observation timestamp, source and confidence.
- Transform detections into a shared world coordinate frame.
- Fuse same-object observations, preserving provenance and rejecting stale data.
- Compare local-only vs cooperative results under identical scenarios.

## Later phases
- CARLA adapter: actor poses, simulated LiDAR/semantic LiDAR, ground truth evaluation.
- Sensor perception without simulator object IDs (3D detection + association).
- Realistic unreliable communication: latency, packet loss, bandwidth limits.
- Cooperative intermediate-feature/BEV fusion inspired by V2VNet.
- Learned spatial-temporal message passing; broader multi-agent graphs.
- Closed-loop planning experiments, with safety constraints.

## Non-goals (initial release)
- Real vehicles, hardware integration, vehicle actuation, certified collision avoidance.
- DSRC/C-V2X protocol implementation or security/consensus stack.
- Claiming learned perception performance from toy detections.

## Success criteria
- An occluded target missing from ego's local-only observations is visible in its cooperative scene model if another vehicle has a fresh observation.
- Frame transforms and staleness filtering are unit-tested.
- Identical seed/scenario runs produce comparable results.
- Report recall and false positives against simulated ground truth; measure age, latency, bandwidth and eventually TTC/collision outcomes.

## Explicit assumptions
- Phase 1 knows global vehicle poses and shared object IDs (simulation oracle), only to validate transport/alignment/fusion logic.
- Realistic perception must later infer detections from sensor data and associate unknown object identities.
- A received observation is not automatically trustworthy or guaranteed to improve safety.

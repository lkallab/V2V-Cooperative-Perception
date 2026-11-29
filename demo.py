from v2v.domain import Detection, PerceptionMessage, Pose2D
from v2v.fusion import cooperative_scene


def main():
    now = 10.0
    ego_pose = Pose2D(0, 0)
    peer_pose = Pose2D(20, 0)
    # Target at world (30, 2) is occluded for ego, seen by peer at local (10, 2).
    ego_detections = ()
    peer_msg = PerceptionMessage("vehicle-B", peer_pose, now,
                                 (Detection("target-1", 10, 2, .95, now),))
    local = cooperative_scene("vehicle-A", ego_pose, ego_detections, (), now)
    cooperative = cooperative_scene("vehicle-A", ego_pose, ego_detections, (peer_msg,), now)
    print("Local-only detected:", sorted(local))
    print("Cooperative detected:", sorted(cooperative))
    print("Cooperative target:", cooperative["target-1"])
    print("NOTE: This toy example validates message handling and transforms, not LiDAR detection.")


if __name__ == "__main__":
    main()

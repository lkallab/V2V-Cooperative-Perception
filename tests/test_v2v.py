import math
import unittest
from v2v.domain import Detection, PerceptionMessage, Pose2D, Vehicle
from v2v.fusion import cooperative_scene, FusedObject
from v2v.scene import SceneModel, SceneObjectStatus
from v2v.perception import PerceptionEngine

class Tests(unittest.TestCase):
    def test_rotation(self):
        x, y = Pose2D(10, 5, math.pi / 2).local_to_world(2, 0)
        self.assertAlmostEqual(x, 10)
        self.assertAlmostEqual(y, 7)

    def test_peer_recovers_occlusion(self):
        message = PerceptionMessage("B", Pose2D(20, 0), 10,
                                    (Detection("pedestrian", 10, 2, .9, 10),))
        self.assertNotIn("pedestrian", cooperative_scene("A", Pose2D(0, 0), (), (), 10))
        scene = cooperative_scene("A", Pose2D(0, 0), (), (message,), 10)
        self.assertAlmostEqual(scene["pedestrian"].x_m, 30)
        self.assertEqual(scene["pedestrian"].source_vehicle_ids, ("B",))

    def test_stale_peer_data_rejected(self):
        message = PerceptionMessage("B", Pose2D(0, 0), 8,
                                    (Detection("target", 2, 0, .9, 8),))
        self.assertEqual(cooperative_scene("A", Pose2D(0, 0), (), (message,), 10), {})

    def test_fusion_multiple_sources(self):
        message = PerceptionMessage("B", Pose2D(0, 0), 10,
                                    (Detection("target", 4, 0, .5, 10),))
        scene = cooperative_scene("A", Pose2D(0, 0),
                                  (Detection("target", 2, 0, .5, 10),), (message,), 10)
        self.assertAlmostEqual(scene["target"].x_m, 3)
        self.assertEqual(scene["target"].source_vehicle_ids, ("A", "B"))

    def test_future_timestamp_rejected(self):
        message = PerceptionMessage("B", Pose2D(0, 0), 10,
                                    (Detection("target", 4, 0, .9, 11),))
        self.assertEqual(cooperative_scene("A", Pose2D(0, 0), (), (message,), 10), {})

    
    def test_world_to_local_round_trip(self):
        pose = Pose2D(
            x_m=20.0,
            y_m=10.0,
            yaw_rad=math.pi / 2
        )

        world_x, world_y = pose.local_to_world(5.0, 3.0)

        local_x, local_y = pose.world_to_local(
            world_x, world_y
        )

        self.assertAlmostEqual(local_x, 5.0)
        self.assertAlmostEqual(local_y, 3.0)

    
    def test_vehicle_pose_update(self):
        initial_pose = Pose2D(
            x_m=10.0,
            y_m=5.0,
            yaw_rad=0.0
        )

        vehicle = Vehicle(
            vehicle_id="vehicle-A",
            pose=initial_pose
        )

        new_pose = Pose2D(
            x_m=20.0,
            y_m=8.0,
            yaw_rad=math.pi / 2
        )

        vehicle.update_pose(new_pose)

        self.assertEqual(vehicle.vehicle_id, "vehicle-A")
        self.assertEqual(vehicle.pose, new_pose)
        self.assertEqual(initial_pose.x_m, 10.0)
        self.assertEqual(initial_pose.y_m, 5.0)

    
    def test_scene_models_are_independent(self):
        scene_a = SceneModel(owner_vehicle_id="vehicle-A")
        scene_b = SceneModel(owner_vehicle_id="vehicle-B")

        object_a = FusedObject(
            object_id="car-1",
            x_m=10.0,
            y_m=5.0,
            confidence=0.9,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=1.0,
        )

        scene_a.update_objects({"car-1": object_a}, now_s=1.0,)

        self.assertEqual(scene_a.get_object("car-1"), object_a)
        self.assertIsNone(scene_b.get_object("car-1"))
        self.assertEqual(scene_b.objects, {})

    
    def test_perception_engine_peer_recovery(self):
        vehicle_a = Vehicle(
            vehicle_id="vehicle-A",
            pose=Pose2D(0.0, 0.0),
        )

        vehicle_b = Vehicle(
            vehicle_id="vehicle-B",
            pose=Pose2D(20.0, 0.0),
        )

        scene_a = SceneModel(owner_vehicle_id="vehicle-A")
        scene_b = SceneModel(owner_vehicle_id="vehicle-B")

        engine_a = PerceptionEngine(vehicle_a, scene_a)

        detection_b = Detection(
            object_id="target-1",
            x_m=10.0,
            y_m=2.0,
            confidence=0.95,
            observed_at_s=1.0,
        )

        message_b = PerceptionMessage(
            sender_id="vehicle-B",
            sender_pose=vehicle_b.pose,
            sent_at_s=1.0,
            detections=(detection_b,),
        )

        engine_a.process(
            local_detections=[],
            received_messages=[message_b],
            now_s=1.0,
        )

        recovered = scene_a.get_object("target-1")

        self.assertIsNotNone(recovered)
        self.assertAlmostEqual(recovered.x_m, 30.0)
        self.assertAlmostEqual(recovered.y_m, 2.0)
        self.assertEqual(
            recovered.source_vehicle_ids,
            ("vehicle-B",),
        )

        # Vehicle B's independent scene was not modified.
        self.assertEqual(scene_b.objects, {})

    
    def test_perception_engine_rejects_wrong_scene_owner(self):
        vehicle_a = Vehicle(
            vehicle_id="vehicle-A",
            pose=Pose2D(0.0, 0.0),
        )

        scene_b = SceneModel(
            owner_vehicle_id="vehicle-B"
        )

        with self.assertRaises(ValueError):
            PerceptionEngine(
                vehicle=vehicle_a,
                scene=scene_b,
            )

    
    def test_perception_engine_local_and_remote_fusion(self):
        vehicle_a = Vehicle(
            vehicle_id="vehicle-A",
            pose=Pose2D(0.0, 0.0),
        )

        scene_a = SceneModel(
            owner_vehicle_id="vehicle-A"
        )

        engine_a = PerceptionEngine(vehicle_a, scene_a)

        local_detection = Detection(
            object_id="target-1",
            x_m=10.0,
            y_m=0.0,
            confidence=0.8,
            observed_at_s=1.0,
        )

        remote_detection = Detection(
            object_id="target-1",
            x_m=12.0,
            y_m=0.0,
            confidence=0.6,
            observed_at_s=1.0,
        )

        message_b = PerceptionMessage(
            sender_id="vehicle-B",
            sender_pose=Pose2D(0.0, 0.0),
            sent_at_s=1.0,
            detections=(remote_detection,),
        )

        engine_a.process(
            local_detections=[local_detection],
            received_messages=[message_b],
            now_s=1.0,
        )

        fused = scene_a.get_object("target-1")

        self.assertIsNotNone(fused)

        expected_x = (
            (10.0 * 0.8 + 12.0 * 0.6)
            / (0.8 + 0.6)
        )

        self.assertAlmostEqual(fused.x_m, expected_x)
        self.assertEqual(
            fused.source_vehicle_ids,
            ("vehicle-A", "vehicle-B"),
        )


    def test_scene_retains_recent_object(self):
        scene = SceneModel(
            owner_vehicle_id="vehicle-A",
            retention_s=0.5,
        )

        obj = FusedObject(
            object_id="car-1",
            x_m=10.0,
            y_m=5.0,
            confidence=0.9,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=1.0,
        )

        scene.update_objects({"car-1": obj}, now_s=1.0)

        # No new observation arrives at t = 1.2.
        scene.update_objects({}, now_s=1.2)

        self.assertEqual(scene.get_object("car-1"), obj)
        self.assertEqual(
            scene.get_object("car-1").last_observed_at_s,
            1.0,
        )

    
    def test_scene_expires_old_object(self):
        scene = SceneModel(
            owner_vehicle_id="vehicle-A",
            retention_s=0.5,
        )

        obj = FusedObject(
            object_id="car-1",
            x_m=10.0,
            y_m=5.0,
            confidence=0.9,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=1.0,
        )

        scene.update_objects({"car-1": obj}, now_s=1.0)

        # The last observation is now 0.6 seconds old.
        scene.update_objects({}, now_s=1.6)

        self.assertIsNone(scene.get_object("car-1"))


    def test_scene_refreshes_object(self):
        scene = SceneModel(
            owner_vehicle_id="vehicle-A",
            retention_s=0.5,
        )

        old_object = FusedObject(
            object_id="car-1",
            x_m=10.0,
            y_m=5.0,
            confidence=0.8,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=1.0,
        )

        new_object = FusedObject(
            object_id="car-1",
            x_m=12.0,
            y_m=5.5,
            confidence=0.95,
            source_vehicle_ids=("vehicle-B",),
            last_observed_at_s=1.3,
        )

        scene.update_objects(
            {"car-1": old_object},
            now_s=1.0,
        )

        scene.update_objects(
            {"car-1": new_object},
            now_s=1.3,
        )

        # The old observation would have expired,
        # but the new observation should still be retained.
        scene.update_objects({}, now_s=1.7)

        result = scene.get_object("car-1")

        self.assertIsNotNone(result)
        self.assertAlmostEqual(result.x_m, 12.0)
        self.assertEqual(result.last_observed_at_s, 1.3)
        self.assertEqual(
            result.source_vehicle_ids,
            ("vehicle-B",),
        )

    
    def test_scene_rejects_out_of_order_update(self):
        scene = SceneModel(
            owner_vehicle_id="vehicle-A",
            retention_s=0.5,
        )

        recent = FusedObject(
            object_id="car-1",
            x_m=20.0,
            y_m=5.0,
            confidence=0.9,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=2.0,
        )

        delayed = FusedObject(
            object_id="car-1",
            x_m=15.0,
            y_m=5.0,
            confidence=0.95,
            source_vehicle_ids=("vehicle-B",),
            last_observed_at_s=1.7,
        )

        scene.update_objects(
            {"car-1": recent},
            now_s=2.0,
        )

        scene.update_objects(
            {"car-1": delayed},
            now_s=2.1,
        )

        result = scene.get_object("car-1")

        self.assertIsNotNone(result)
        self.assertAlmostEqual(result.x_m, 20.0)
        self.assertEqual(result.last_observed_at_s, 2.0)
        self.assertEqual(
            result.source_vehicle_ids,
            ("vehicle-A",),
        )

    
    def test_scene_object_status_transitions(self):
        scene = SceneModel(
            owner_vehicle_id="vehicle-A",
            retention_s=0.5,
        )

        obj = FusedObject(
            object_id="car-1",
            x_m=10.0,
            y_m=5.0,
            confidence=0.9,
            source_vehicle_ids=("vehicle-A",),
            last_observed_at_s=1.0,
        )

        # The object is freshly observed.
        scene.update_objects({"car-1": obj}, now_s=1.0)

        self.assertEqual(
            scene.get_object_status("car-1"),
            SceneObjectStatus.OBSERVED,
        )

        # No new observation arrives.
        scene.update_objects({}, now_s=1.2)

        self.assertEqual(
            scene.get_object_status("car-1"),
            SceneObjectStatus.RETAINED,
        )

        # The observation expires.
        scene.update_objects({}, now_s=1.6)

        self.assertIsNone(
            scene.get_object_status("car-1")
        )









if __name__ == "__main__":
    unittest.main()

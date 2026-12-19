import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "launch"))
from apple_detector import locate_surface
from pick_apple import HandoverTask


class HandoverTests(unittest.TestCase):
    def test_depth_projection(self):
        image = np.full((480, 640), 0.8, dtype=np.float32)
        image[230:251, 310:331] = 0.6
        point = locate_surface(image, (580.0, 580.0, 320.0, 240.0))
        self.assertAlmostEqual(point.x, 0.0)
        self.assertAlmostEqual(point.y, 0.0)
        self.assertAlmostEqual(point.z, 0.6, places=6)

    def test_failed_receiving_gripper_retains_object(self):
        task = Mock()
        task.owner = "left"
        task.pose.return_value = True
        task.gripper.side_effect = [True, False]
        self.assertFalse(HandoverTask.handover(task))
        self.assertEqual(task.owner, "left")
        self.assertEqual(task.gripper.call_count, 2)

    def test_receiving_gripper_succeeds_before_release(self):
        task = Mock()
        task.owner = "left"
        task.pose.return_value = True
        def grip(side, opened):
            if side == "left":
                self.assertEqual(task.owner, "right")
            return True
        task.gripper.side_effect = grip
        self.assertTrue(HandoverTask.handover(task))
        self.assertEqual(task.owner, "right")


if __name__ == "__main__":
    unittest.main()

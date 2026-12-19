import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume, Constraints, JointConstraint, OrientationConstraint, PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener, TransformException
from spawn_table_scene import scene_diff, table_scene

HANDOVER_POS = (0.362, 0.020, 0.563)
HANDOVER_OFFSET = 0.055
PLACE_POS = (0.35, -0.2, 0.44)
CUBE_ORIGIN = (0.3, 0.02, 0.44)
HOVER_OFFSET = 0.08
GRASP_OFFSET = -0.02
HALF_ROOT = math.sqrt(0.5)
DOWN = (HALF_ROOT, HALF_ROOT, 0.0, 0.0)
LEFT_RECEIVE = (0.0, HALF_ROOT, -HALF_ROOT, 0.0)
RIGHT_RECEIVE = (-0.5, -0.5, -0.5, 0.5)
READY = {"left": (0.0, -1.5, 0.0, 1.5, 0.0, 0.0, 0.0),
         "right": (0.0, 1.5, 0.0, 1.5, 0.0, 0.0, 0.0)}


def tcp(side):
    return f"openarm_{side}_hand_tcp"


def wait_result(future, seconds):
    deadline = time.monotonic() + seconds
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    return future.result() if future.done() else None


class HandoverTask(Node):
    def __init__(self):
        super().__init__("dual_arm_handover")
        self.moveit = ActionClient(self, MoveGroup, "/move_action")
        self.hands = {
            side: ActionClient(self, GripperCommand, f"/{side}_hand_controller/gripper_cmd")
            for side in READY
        }
        self.apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.cube = self.create_publisher(Float64MultiArray, "/cube_controller/commands", 10)
        self.create_subscription(Point, "/apple_location", self.receive_target, 10)
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.owner = None
        self.target = None
        self.target_ready = threading.Event()
        self.create_timer(0.002, self.follow_hand)

    def receive_target(self, point):
        if self.target is None and math.isfinite(point.x + point.y + point.z):
            if abs(point.x) >= 0.01 or abs(point.y) >= 0.01:
                self.target = (point.x, point.y, point.z)
                self.target_ready.set()

    def follow_hand(self):
        owner = self.owner
        if owner is None:
            return
        try:
            transform = self.transforms.lookup_transform("world", tcp(owner), Time())
        except TransformException:
            return
        p = transform.transform.translation
        self.cube.publish(Float64MultiArray(
            data=[value - origin for value, origin in zip((p.x, p.y, p.z), CUBE_ORIGIN)]
        ))

    def action(self, client, goal, timeout):
        response = wait_result(client.send_goal_async(goal), 10.0)
        if response is None or not response.accepted:
            return None
        result = wait_result(response.get_result_async(), timeout)
        if result is None:
            response.cancel_goal_async()
            return None
        return result.result if result.status == GoalStatus.STATUS_SUCCEEDED else None

    def gripper(self, side, opened):
        goal = GripperCommand.Goal()
        goal.command.position = 0.06 if opened else 0.03
        goal.command.max_effort = -1.0 if opened else 1.0
        result = self.action(self.hands[side], goal, 10.0)
        success = result is not None and result.reached_goal
        if not success:
            self.get_logger().error(f"{side} 夹爪未到达目标")
        return success

    def move(self, side, constraints):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = f"{side}_arm"
        request.workspace_parameters.header.frame_id = "world"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.05
        request.max_acceleration_scaling_factor = 0.05
        request.goal_constraints = [constraints]
        result = self.action(self.moveit, goal, 180.0)
        code = result.error_code.val if result is not None else None
        self.get_logger().info(f"{side} MoveIt result: {code}")
        return code == 1

    def ready(self, side):
        constraints = Constraints()
        for index, angle in enumerate(READY[side], 1):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=f"openarm_{side}_joint{index}", position=angle,
                tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        return self.move(side, constraints)

    def pose(self, side, xyz, quat, tolerance):
        link = tcp(side)
        center = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]),
                      orientation=Quaternion(w=1.0))
        volume = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.BOX,
                                                           dimensions=[tolerance] * 3)],
                                primitive_poses=[center])
        position = PositionConstraint(link_name=link, constraint_region=volume, weight=1.0)
        position.header.frame_id = "world"
        orientation = OrientationConstraint(
            link_name=link, orientation=Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3]),
            absolute_x_axis_tolerance=0.05, absolute_y_axis_tolerance=0.05,
            absolute_z_axis_tolerance=0.05, weight=1.0)
        orientation.header.frame_id = "world"
        return self.move(side, Constraints(position_constraints=[position],
                                           orientation_constraints=[orientation]))

    def collision(self, name, geometry=None, xyz=None):
        return self.update_scene(scene_diff(name, geometry, xyz))

    def update_scene(self, diff):
        reply = wait_result(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=diff)), 10)
        return reply is not None and reply.success

    def pick(self, target):
        x, y, surface = target
        hover = (x, y, surface + HOVER_OFFSET)
        if not self.collision("apple_protection_sphere",
                              SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.06]),
                              (x, y, surface - 0.03)):
            return False
        approached = self.pose("left", hover, DOWN, 0.001) and self.gripper("left", True)
        removed = self.collision("apple_protection_sphere")
        if not approached or not removed:
            return False
        if not self.pose("left", (x, y, surface + GRASP_OFFSET), DOWN, 0.01):
            self.pose("left", hover, DOWN, 0.01)
            return False
        if not self.gripper("left", False):
            return False
        self.owner = "left"
        return self.pose("left", hover, DOWN, 0.01)

    def handover(self):
        x, y, z = HANDOVER_POS
        if not self.pose("left", HANDOVER_POS, LEFT_RECEIVE, 0.02):
            return False
        if not self.gripper("right", True):
            return False
        if not self.pose("right", (x, y - HANDOVER_OFFSET, z), RIGHT_RECEIVE, 0.02):
            return False
        if not self.gripper("right", False):
            return False
        self.owner = "right"
        return self.gripper("left", True)

    def place(self):
        x, y, z = PLACE_POS
        hover = (x, y, z + HOVER_OFFSET)
        if not self.pose("right", hover, DOWN, 0.02):
            return False
        if not self.pose("right", PLACE_POS, DOWN, 0.01):
            return False
        if not self.gripper("right", True):
            return False
        self.owner = None
        return self.pose("right", hover, DOWN, 0.02) and self.ready("right") and self.ready("left")

    def run(self):
        if not all(client.wait_for_server(timeout_sec=60) for client in
                   (self.moveit, *self.hands.values())):
            self.get_logger().error("运动服务未就绪")
            return
        if not self.apply_scene.wait_for_service(timeout_sec=30):
            self.get_logger().error("规划场景服务未就绪")
            return
        if not self.update_scene(table_scene()):
            self.get_logger().error("桌面碰撞体添加失败")
            return
        if not (self.ready("right") and self.ready("left")):
            self.get_logger().error("准备位执行失败")
            return
        self.get_logger().info("双臂就绪，等待视觉目标")
        while rclpy.ok() and not self.target_ready.wait(0.2):
            pass
        if not rclpy.ok():
            return
        for name, operation in (("左臂抓取", lambda: self.pick(self.target)),
                                ("双臂交接", self.handover), ("右臂放置及复位", self.place)):
            if not operation():
                self.get_logger().error(f"{name}失败，任务停止")
                return
            self.get_logger().info(f"{name}完成")
        self.get_logger().info("双臂抓取、交接、放置完成")


def main():
    rclpy.init()
    task = HandoverTask()
    worker = threading.Thread(target=task.run, daemon=True)
    worker.start()
    try:
        rclpy.spin(task)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        worker.join(timeout=2)
        task.destroy_node()


if __name__ == "__main__":
    main()

import rclpy
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def scene_diff(name, geometry=None, xyz=None):
    obj = CollisionObject(id=name, operation=CollisionObject.REMOVE)
    obj.header.frame_id = "world"
    if geometry is not None:
        obj.operation = CollisionObject.ADD
        obj.primitives = [geometry]
        obj.primitive_poses = [Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]),
                                    orientation=Quaternion(w=1.0))]
    diff = PlanningScene(is_diff=True)
    diff.world.collision_objects = [obj]
    return diff


def table_scene():
    table = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[0.4, 0.35])
    return scene_diff("ornate_table", table, (0.5, 0.0, 0.2))


def main():
    rclpy.init()
    node = rclpy.create_node("table_spawner")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    try:
        if not client.wait_for_service(timeout_sec=30):
            raise RuntimeError("规划场景服务未就绪")
        future = client.call_async(ApplyPlanningScene.Request(scene=table_scene()))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or not future.result().success:
            raise RuntimeError("桌面碰撞体添加失败")
        node.get_logger().info("桌面碰撞体已添加")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

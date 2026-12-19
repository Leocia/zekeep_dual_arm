import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener, TransformException


def locate_surface(depth, intrinsics):
    """Depth segmentation and pinhole projection, in meters."""
    mask = ((depth > 0.3) & (depth < 0.75)).astype(np.uint8)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < 50:
        return None
    moments = cv2.moments(contour)
    if not moments["m00"]:
        return None
    u = int(moments["m10"] / moments["m00"])
    v = int(moments["m01"] / moments["m00"])
    z = float(depth[v, u])
    if not 0.3 < z < 1.5:
        return None
    fx, fy, cx, cy = intrinsics
    return Point(x=(u - cx) * z / fx, y=(v - cy) * z / fy, z=z)


class DepthTarget(Node):
    def __init__(self):
        super().__init__("depth_target")
        self.bridge = CvBridge()
        self.intrinsics = None
        self.target = None
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.publisher = self.create_publisher(Point, "/apple_location", 10)
        self.create_subscription(CameraInfo, "/my_cam/camera_info", self.calibrate, 10)
        self.create_subscription(Image, "/my_cam/depth", self.detect, 10)

    def calibrate(self, info):
        if info.k[0] > 0 and info.k[4] > 0:
            self.intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])

    def detect(self, frame):
        if self.target is None and self.intrinsics is not None:
            point = locate_surface(self.bridge.imgmsg_to_cv2(frame, "32FC1"), self.intrinsics)
            if point is None:
                return
            local = PointStamped()
            local.header.frame_id = frame.header.frame_id
            local.point = point
            try:
                transform = self.transforms.lookup_transform("world", local.header.frame_id, Time())
            except TransformException:
                return
            self.target = do_transform_point(local, transform).point
            p = self.target
            self.get_logger().info(f"视觉目标锁定 ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}) m")
        if self.target is not None:
            self.publisher.publish(self.target)


def main():
    rclpy.init()
    node = DepthTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

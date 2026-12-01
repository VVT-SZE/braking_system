"""Publish perception detections as boxes and labels for Foxglove.

A dobozokat a base_linkből visszaforgatja a LiDAR saját frame-jébe, így a nyers
pontfelhővel együtt, egy frame-ben látszanak. Ez csak a megjelenítést érinti: a
/perception/detections (a planner bemenete) base_linkben marad.
"""

import math
from copy import deepcopy

import rclpy
from autoware_perception_msgs.msg import DetectedObjects
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def to_lidar_frame(pose, tx, ty, tz, yaw):
    """A perception_node szenzor -> base_link transzformjának inverze.

    Ott csak eltolás + yaw körüli forgatás van, ezért itt is: így a doboz
    pontosan azokra a nyers pontokra kerül vissza, amelyekből a modell látta.
    """
    dx = pose.position.x - tx
    dy = pose.position.y - ty
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    pose.position.x = dx * cos_y + dy * sin_y
    pose.position.y = -dx * sin_y + dy * cos_y
    pose.position.z -= tz

    box_yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w) - yaw
    pose.orientation.z = math.sin(box_yaw / 2.0)
    pose.orientation.w = math.cos(box_yaw / 2.0)


class DetectionVisualizer(Node):
    def __init__(self):
        super().__init__("aeb_detection_visualizer")

        self.declare_parameter("input_topic", "/perception/detections")
        self.declare_parameter("output_topic", "/perception/markers")
        self.declare_parameter("lidar_topic", "/luminar_pcl")

        self.publisher = self.create_publisher(
            MarkerArray,
            self.get_parameter("output_topic").value,
            10,
        )
        self.subscription = self.create_subscription(
            DetectedObjects,
            self.get_parameter("input_topic").value,
            self.on_detections,
            10,
        )

        # A LiDAR frame neve a pontfelhő fejlécéből derül ki. Ehhez egyetlen
        # üzenet elég, utána leiratkozunk (a pontfelhő nagy, Pythonban drága).
        self.lidar_frame = None
        self.lidar_subscription = self.create_subscription(
            PointCloud2,
            self.get_parameter("lidar_topic").value,
            self.on_pointcloud,
            qos_profile_sensor_data,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info(
            "Megjelenítés: /perception/detections -> /perception/markers"
        )

    def on_pointcloud(self, msg):
        if self.lidar_frame is not None:
            return
        self.lidar_frame = msg.header.frame_id
        self.destroy_subscription(self.lidar_subscription)
        self.get_logger().info(
            f"A markerek a LiDAR frame-jében jelennek meg: '{self.lidar_frame}'"
        )

    def lidar_transform(self, base_frame):
        """(tx, ty, tz, yaw) a LiDAR -> base_frame transzformból, vagy None."""
        if self.lidar_frame is None:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                base_frame, self.lidar_frame, Time()
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"Nincs TF, a markerek '{base_frame}' frame-ben maradnak: {exc}",
                throttle_duration_sec=5.0,
            )
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        return t.x, t.y, t.z, 2.0 * math.atan2(q.z, q.w)

    def on_detections(self, msg):
        markers = MarkerArray()

        transform = self.lidar_transform(msg.header.frame_id)
        header = deepcopy(msg.header)
        if transform is not None:
            header.frame_id = self.lidar_frame

        # Remove previous boxes, including when the new detection list is empty.
        clear = Marker()
        clear.header = deepcopy(header)
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        for index, obj in enumerate(msg.objects):
            box = Marker()
            box.header = deepcopy(header)
            box.ns = "detection_boxes"
            box.id = index
            box.type = Marker.CUBE
            box.action = Marker.ADD

            # Perception already publishes the geometric center of the box.
            box.pose = deepcopy(obj.kinematics.pose_with_covariance.pose)
            if transform is not None:
                to_lidar_frame(box.pose, *transform)
            box.scale.x = float(obj.shape.dimensions.x)
            box.scale.y = float(obj.shape.dimensions.y)
            box.scale.z = float(obj.shape.dimensions.z)

            box.color.r = 0.1
            box.color.g = 1.0
            box.color.b = 0.2
            box.color.a = 0.35

            markers.markers.append(box)

            label = Marker()
            label.header = deepcopy(header)
            label.ns = "detection_labels"
            label.id = index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = deepcopy(box.pose.position)
            label.pose.position.z += box.scale.z / 2.0 + 0.6
            label.pose.orientation.w = 1.0
            label.scale.z = 0.5

            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0

            # Current perception postprocessing forwards only the car class.
            label.text = (
                f"car score={obj.existence_probability:.2f}"
            )
            markers.markers.append(label)

        self.publisher.publish(markers)

        self.get_logger().info(
            f"{len(msg.objects)} detekció megjelenítése",
            throttle_duration_sec=2.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = DetectionVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

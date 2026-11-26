"""Display generated plant visuals at their live Gazebo link poses in RViz."""

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from gazebo_msgs.msg import LinkStates
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


def _pose(text):
    values = [float(value) for value in (text or "0 0 0 0 0 0").split()]
    if len(values) != 6:
        raise ValueError(f"Expected an SDF x y z roll pitch yaw pose: {text}")
    x, y, z, roll, pitch, yaw = values
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (x, y, z), (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _compose(first, second):
    position, rotation = first
    offset, offset_rotation = second
    vector = (offset[0], offset[1], offset[2], 0.0)
    inverse = (-rotation[0], -rotation[1], -rotation[2], rotation[3])
    rotated = _multiply(_multiply(rotation, vector), inverse)
    return tuple(position[i] + rotated[i] for i in range(3)), _multiply(rotation, offset_rotation)


def _mesh_uri(text, model_dir):
    if text.startswith("model://"):
        raise ValueError(f"Generated plant visual has an unresolved model URI: {text}")
    path = Path(text.removeprefix("file://"))
    return (path if path.is_absolute() else model_dir / path).resolve().as_uri()


def _markers(model_sdf, model_pose_text):
    root = ET.parse(model_sdf).getroot()
    model = root.find("model")
    if model is None:
        raise ValueError(f"No SDF model in {model_sdf}")
    model_pose = _compose(_pose(model_pose_text), _pose(model.findtext("pose")))
    messages = MarkerArray()
    visuals_by_link = {}
    for link in model.findall("link"):
        link_pose = _compose(model_pose, _pose(link.findtext("pose")))
        for visual in link.findall("visual"):
            geometry = visual.find("geometry")
            if geometry is None or len(geometry) != 1:
                continue
            shape = geometry[0]
            marker = Marker()
            marker.header.frame_id = "world"
            marker.ns = "plant_visuals"
            marker.id = len(messages.markers)
            marker.action = Marker.ADD
            visual_pose = _pose(visual.findtext("pose"))
            position, rotation = _compose(link_pose, visual_pose)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
            marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = rotation
            marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
            if shape.tag == "mesh":
                marker.type = Marker.MESH_RESOURCE
                marker.mesh_resource = _mesh_uri(shape.findtext("uri"), model_sdf.parent)
                marker.mesh_use_embedded_materials = True
                marker.scale.x, marker.scale.y, marker.scale.z = [
                    float(value) for value in (shape.findtext("scale") or "1 1 1").split()
                ]
            elif shape.tag == "box":
                marker.type = Marker.CUBE
                marker.scale.x, marker.scale.y, marker.scale.z = [float(value) for value in shape.findtext("size").split()]
            elif shape.tag == "cylinder":
                marker.type = Marker.CYLINDER
                marker.scale.x = marker.scale.y = 2 * float(shape.findtext("radius"))
                marker.scale.z = float(shape.findtext("length"))
            elif shape.tag == "sphere":
                marker.type = Marker.SPHERE
                marker.scale.x = marker.scale.y = marker.scale.z = 2 * float(shape.findtext("radius"))
            else:
                continue
            if shape.tag != "mesh":
                rgba = visual.findtext("material/diffuse") or visual.findtext("material/ambient")
                if rgba:
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = [float(value) for value in rgba.split()]
            messages.markers.append(marker)
            visuals_by_link.setdefault(f"{model.get('name')}::{link.get('name')}", []).append((marker, visual_pose))
    return messages, visuals_by_link


def main():
    model_sdf = Path(sys.argv[1]).resolve()
    model_pose = sys.argv[2]
    messages, visuals_by_link = _markers(model_sdf, model_pose)
    rclpy.init()
    node = rclpy.create_node("so101_plant_rviz_markers")
    publisher = node.create_publisher(
        MarkerArray, "/plant_visuals",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
    )

    def publish_initial():
        publisher.publish(messages)
        node.get_logger().info(f"Published {len(messages.markers)} initial plant visual markers from {model_sdf}")
        timer.cancel()

    live_reported = False

    def update_from_gazebo(states):
        nonlocal live_reported
        updated = 0
        for name, pose in zip(states.name, states.pose):
            for marker, visual_pose in visuals_by_link.get(name, ()):
                link_pose = (
                    (pose.position.x, pose.position.y, pose.position.z),
                    (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
                )
                position, rotation = _compose(link_pose, visual_pose)
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
                marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = rotation
                updated += 1
        if updated:
            publisher.publish(messages)
            if not live_reported:
                node.get_logger().info(f"Following {updated} plant visuals from Gazebo link_states")
                live_reported = True

    subscription = node.create_subscription(LinkStates, "/link_states", update_from_gazebo, 1)
    timer = node.create_timer(1.0, publish_initial)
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

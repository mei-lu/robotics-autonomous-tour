#!/usr/bin/env python3
"""Generate a course robot model with map-frame pose odometry.

DiffDrive remains the velocity actuator, but its wheel-integrated odometry is
renamed. Gazebo's pose-based OdometryPublisher supplies /odom and /tf so map
waypoints do not inherit unannounced wheel-odometry drift in this assignment.
"""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def patch_model(source, destination, sim):
    tree = ET.parse(source)
    model = tree.getroot().find("model")
    if model is None:
        raise ValueError("expected <sdf><model> robot model")
    drive = next((p for p in model.findall("plugin")
                  if "DiffDrive" in p.attrib.get("name", "")), None)
    if drive is None:
        raise ValueError("DiffDrive plugin missing")
    drive.find("odom_topic").text = "wheel_odom"
    drive.find("tf_topic").text = "/wheel_tf"
    drive.find("frame_id").text = "wheel_odom"

    prefix, namespace = (("gz-sim", "gz::sim") if sim == "jazzy" else
                         ("ignition-gazebo", "ignition::gazebo"))
    plugin = ET.SubElement(model, "plugin",
                           filename=f"{prefix}-odometry-publisher-system",
                           name=f"{namespace}::systems::OdometryPublisher")
    for key, value in {
        "odom_frame": "map",
        "robot_base_frame": "base_footprint",
        "odom_topic": "odom",
        "tf_topic": "/tf",
        "odom_publish_frequency": "30",
        "dimensions": "2",
        "gaussian_noise": "0",
    }.items():
        ET.SubElement(plugin, key).text = value
    # Keep full-resolution perception while reducing software-rendering load
    # on student laptops. LiDAR and odometry retain their original rates.
    cameras = model.findall(".//sensor[@type='camera']")
    if len(cameras) != 1:
        raise ValueError("expected one course RGB camera")
    cameras[0].find("update_rate").text = "15"
    for link_name, collision_name, topic in (
            ("base_link", "base_collision", "base"),
            ("wheel_left_link", "wheel_left_collision", "wheel_left"),
            ("wheel_right_link", "wheel_right_collision", "wheel_right")):
        link = next((item for item in model.findall("link")
                     if item.get("name") == link_name), None)
        if link is None or not any(item.get("name") == collision_name
                                   for item in link.findall("collision")):
            raise ValueError(f"missing collision {link_name}/{collision_name}")
        sensor = ET.SubElement(link, "sensor", name=f"{topic}_contact",
                               type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "50"
        ET.SubElement(sensor, "topic").text = f"/hw3/contacts/{topic}"
        ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = collision_name
    ET.indent(tree, space="  ")
    Path(destination).parent.mkdir(parents=True, exist_ok=True)
    tree.write(destination, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--sim", choices=("humble", "jazzy"), required=True)
    args = parser.parse_args()
    patch_model(args.source, args.out, args.sim)

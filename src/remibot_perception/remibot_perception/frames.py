"""Frame names and optical conventions shared by hardware, TF and MuJoCo."""

import math

import numpy as np
from geometry_msgs.msg import TransformStamped
import yaml


EXTERNAL = "external_camera"
GRIPPER = "gripper_camera"
MOUNTS = {EXTERNAL: ("base_link", "external_camera_mount"),
          GRIPPER: ("gripper_base", "gripper_camera_mount")}
COLOR = "external_camera_color_optical_frame"
DEPTH = "external_camera_depth_optical_frame"
LEFT_IR = "external_camera_left_ir_optical_frame"
RIGHT_IR = "external_camera_right_ir_optical_frame"
HAND = "gripper_camera_optical_frame"
OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
RENDER = OPTICAL @ np.diag([1, -1, -1])


def rotation(rpy):
    r, p, y = rpy
    cx, cy, cz = map(math.cos, (r, p, y))
    sx, sy, sz = map(math.sin, (r, p, y))
    return np.array([[cz*cy, cz*sy*sx-sz*cx, cz*sy*cx+sz*sx],
                     [sz*cy, sz*sy*sx+cz*cx, sz*sy*cx-cz*sx], [-sy, cy*sx, cy*cx]])


def quaternion(matrix):
    # The largest component avoids division by a near-zero scalar at 180 degrees.
    m = np.asarray(matrix)
    candidates = np.array([1 + m[0, 0]-m[1, 1]-m[2, 2], 1 - m[0, 0]+m[1, 1]-m[2, 2],
                           1 - m[0, 0]-m[1, 1]+m[2, 2], 1 + np.trace(m)])
    i = int(candidates.argmax())
    axes = ((m[2, 1]-m[1, 2]), (m[0, 2]-m[2, 0]), (m[1, 0]-m[0, 1]))
    xy, xz, yz = m[0, 1]+m[1, 0], m[0, 2]+m[2, 0], m[1, 2]+m[2, 1]
    q = np.array(([candidates[0], xy, xz, axes[0]], [xy, candidates[1], yz, axes[1]],
                  [xz, yz, candidates[2], axes[2]], [*axes, candidates[3]])[i])
    return tuple(map(float, q / np.linalg.norm(q)))


def transform(parent, child, xyz, matrix, stamp):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, stamp
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, xyz)
    (msg.transform.rotation.x, msg.transform.rotation.y,
     msg.transform.rotation.z, msg.transform.rotation.w) = quaternion(matrix)
    return msg


def load_mounts(path, scope):
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict) or data.get("schema") != 1 or data.get("scope") != scope:
        raise ValueError(f"Expected schema 1 with scope: {scope}")
    if scope == "physical_measured" and not data.get("provenance"):
        raise ValueError("Measured transforms require a calibration provenance")
    mounts = data.get("mounts")
    if not isinstance(mounts, dict) or set(mounts) != set(MOUNTS):
        raise ValueError("Expected external_camera and gripper_camera mounts")
    for name, pose in mounts.items():
        if not isinstance(pose, dict) or pose.get("parent") != MOUNTS[name][0]:
            raise ValueError(f"Unexpected parent for {name}")
        for key in ("xyz_m", "rpy_rad"):
            values = pose.get(key)
            if (not isinstance(values, list) or len(values) != 3
                    or not all(type(value) in (float, int) and math.isfinite(value) for value in values)):
                raise ValueError(f"Expected three finite values for {name}.{key}")
    return data


def mounting_tf(config, stamp, active=MOUNTS):
    transforms = []
    for name in active:
        parent, mount = MOUNTS[name]
        pose = config["mounts"][name]
        transforms.append(transform(parent, mount, pose["xyz_m"], rotation(pose["rpy_rad"]), stamp))
    return transforms


def optical_tf(stamp, external=True, gripper=True):
    transforms = []
    for enabled, camera, optical in ((external, EXTERNAL, COLOR), (gripper, GRIPPER, HAND)):
        if enabled:
            transforms.append(transform(MOUNTS[camera][1], optical, (0, 0, 0), OPTICAL, stamp))
    return transforms


def sdk_tf(parent, child, extrinsics, stamp):
    # SDK pose maps parent coordinates into child coordinates. TF stores the inverse.
    matrix = np.asarray(extrinsics.rotation).reshape(3, 3, order="F")
    return transform(parent, child, -matrix.T @ extrinsics.translation, matrix.T, stamp)


def points_at_time(buffer, xyz, source_header, target):
    """Transform optical XYZ through TF2 at the sensor stamp. Propagates lookup errors."""
    from rclpy.time import Time

    tf = buffer.lookup_transform(target, source_header.frame_id, Time.from_msg(source_header.stamp)).transform
    q = tf.rotation
    xyz = np.asarray(xyz, dtype=np.float64)
    axis = np.array([q.x, q.y, q.z])
    # Quaternion rotation using two cross products.
    offset = 2 * np.cross(axis, xyz)
    return xyz + q.w * offset + np.cross(axis, offset) + [tf.translation.x, tf.translation.y, tf.translation.z]

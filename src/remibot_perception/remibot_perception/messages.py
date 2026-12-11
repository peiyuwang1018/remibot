"""ROS image, CameraInfo and PointCloud2 serialization."""

import sys

import numpy as np
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header


def header(frame, timing):
    return Header(frame_id=frame, stamp=timing.msg())


def image(array, encoding, hdr):
    array = np.ascontiguousarray(array)
    return Image(header=hdr, height=array.shape[0], width=array.shape[1], encoding=encoding,
                 is_bigendian=int(sys.byteorder == "big"), step=array.strides[0], data=array.tobytes())


def info(width, height, matrix=None, coefficients=(), model=""):
    msg = CameraInfo(width=width, height=height)
    if matrix is None:
        return msg
    k = np.asarray(matrix, dtype=float).reshape(3, 3)
    msg.k = k.ravel().tolist()
    msg.r = np.eye(3).ravel().tolist()
    msg.p = np.column_stack((k, np.zeros(3))).ravel().tolist()
    msg.d = list(map(float, coefficients))
    msg.distortion_model = model
    return msg


def sdk_info(intrinsics):
    matrix = [[intrinsics.fx, 0, intrinsics.ppx], [0, intrinsics.fy, intrinsics.ppy], [0, 0, 1]]
    device_model = str(intrinsics.model).rsplit(".", 1)[-1]
    if device_model == "none" or not any(intrinsics.coeffs):
        model, d = "plumb_bob", [0.0] * 5
    elif device_model == "brown_conrady":
        model, d = "plumb_bob", intrinsics.coeffs
    elif device_model == "kannala_brandt4":
        model, d = "equidistant", intrinsics.coeffs[:4]
    else:
        raise ValueError(f"No standard ROS distortion mapping for RealSense profile {device_model}")
    return info(intrinsics.width, intrinsics.height, matrix, d, model)


def cloud(xyz, rgb, hdr):
    xyz, rgb = np.asarray(xyz), np.asarray(rgb, dtype=np.uint32)
    packed_rgb = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
    packed = np.empty((len(xyz), 4), dtype="<f4")
    packed[:, :3] = xyz
    packed.view("<u4")[:, 3] = packed_rgb
    fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
              for name, offset in (("x", 0), ("y", 4), ("z", 8), ("rgb", 12))]
    return PointCloud2(header=hdr, height=1, width=len(xyz), fields=fields,
                       is_bigendian=False, point_step=16, row_step=16*len(xyz), is_dense=True,
                       data=packed.tobytes())

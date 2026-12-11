"""One acquisition loop per physical camera, using the existing drivers."""

from pathlib import Path
import time

import numpy as np

from . import frames, messages
from .timing import DeviceClock, PublicationRate, anchors


class AlignedMetricDepth:
    """Convert registered native stereo Z to RGB optical Z on the RGB raster."""

    def __init__(self, rgb_info, calibration):
        import cv2

        matrix = np.asarray(rgb_info.k).reshape(3, 3)
        distortion = np.asarray(rgb_info.d)
        y, x = np.indices((rgb_info.height, rgb_info.width), dtype=np.float32)
        if not distortion.any():
            x = (x - matrix[0, 2]) / matrix[0, 0]
            y = (y - matrix[1, 2]) / matrix[1, 1]
        else:
            pixels = np.ascontiguousarray(np.stack((x, y), axis=-1).reshape(-1, 1, 2))
            method = cv2.fisheye.undistortPoints if rgb_info.distortion_model == "equidistant" else cv2.undistortPoints
            x, y = np.moveaxis(method(pixels, matrix, distortion).reshape(*x.shape, 2), -1, 0)
        rz = calibration.color_to_depth.rotation[2::3]
        z_factor = rz[0]*x + rz[1]*y + rz[2]
        self.inverse_factor = np.full(x.shape, np.nan, np.float32)
        np.divide(1, z_factor, out=self.inverse_factor, where=z_factor > 1e-8)
        self.tz = calibration.color_to_depth.translation[2]
        self.scale = calibration.depth_scale

    def convert(self, raw):
        depth = raw.astype(np.float32)
        depth *= self.scale
        depth -= self.tz
        depth[(raw == 0) | (depth <= 0)] = np.nan
        depth *= self.inverse_factor
        return depth


def external(node):
    from perception.camera import RealSenseCamera, StreamConfig
    from perception.pointcloud import CloudProjector

    cfg = StreamConfig(fps=node.option("external_fps"), stereo=node.option("infrared"), retain_aligned_depth=True)
    cloud_rate = PublicationRate(node.cloud_period)
    with RealSenseCamera(cfg) as camera:
        calibration = camera.calibration
        stamp = node.system_stamp()
        transforms = frames.optical_tf(stamp, gripper=False)
        transforms.append(frames.sdk_tf(frames.COLOR, frames.DEPTH, calibration.color_to_depth, stamp))
        profiles = {"color": (calibration.color_intrinsics, frames.COLOR),
                    "depth": (calibration.native_depth_intrinsics, frames.DEPTH),
                    "aligned_depth": (calibration.color_intrinsics, frames.COLOR)}
        if cfg.stereo:
            for name, frame, intrinsics, extrinsics in zip(
                    ("left_ir", "right_ir"), (frames.LEFT_IR, frames.RIGHT_IR),
                    (calibration.left_ir_intrinsics, calibration.right_ir_intrinsics), calibration.depth_to_ir):
                transforms.append(frames.sdk_tf(frames.DEPTH, frame, extrinsics, stamp))
                profiles[name] = intrinsics, frame
        node.static(transforms)
        infos = {key: messages.sdk_info(value[0]) for key, value in profiles.items()}
        align = AlignedMetricDepth(infos["color"], calibration)
        node.get_logger().info(f"RealSense {camera.device_serial}: {cfg.width}x{cfg.height} at {cfg.fps} FPS")
        output = node.option("factory_intrinsics_output")
        if output:
            from perception.camera import intrinsics_metadata
            from gripper_camera.experiments import write_json

            write_json(Path(output), {"serial": camera.device_serial,
                                      "color": intrinsics_metadata(calibration.color_intrinsics)})
        clocks = {key: DeviceClock() for key in ("color", "depth", "left_ir", "right_ir")}
        last = {}
        projector = CloudProjector()
        while not node.stop.is_set():
            packet = camera.poll()
            if packet is None:
                node.stop.wait(0.002)
                continue
            anchor = anchors(node, packet.arrival_steady_ns, packet.arrival_wall_ns)
            sources = {
                "color": (packet.rgb_timestamp_ms, packet.rgb_timestamp_domain, packet.rgb_frame_number),
                "depth": (packet.depth_timestamp_ms, packet.depth_timestamp_domain, packet.depth_frame_number),
            }
            if cfg.stereo:
                sources.update({key: (ir.timestamp_ms, ir.timestamp_domain, ir.frame_number)
                                for key, ir in (("left_ir", packet.left_ir), ("right_ir", packet.right_ir))})
            stamps, observed = {}, {}
            for key, (raw, domain, sequence) in sources.items():
                sample = int(round(raw * 1_000_000)), str(domain).rsplit(".", 1)[-1], sequence
                observed[key] = sample
                if sequence == last.get(key):
                    continue
                node.sequence(frames.EXTERNAL, key, sequence)
                last[key] = sequence
                timing = clocks[key].convert(*sample, *anchor)
                if timing is None:
                    node.drop(frames.EXTERNAL, key + "_invalid_timestamp")
                elif node.fresh(frames.EXTERNAL, timing):
                    stamps[key] = timing
            if "color" in stamps:
                node.publish_image(frames.EXTERNAL, "color", packet.rgb, "rgb8", infos["color"],
                                   frames.COLOR, stamps["color"])
                node.pair(0, stamps["color"])
            if "depth" in stamps:
                timing = stamps["depth"]
                depth_m = packet.raw_depth.astype(np.float32) * calibration.depth_scale
                depth_m[packet.raw_depth == 0] = np.nan
                node.publish_image(frames.EXTERNAL, "depth", depth_m, "32FC1", infos["depth"], frames.DEPTH, timing)
                aligned = align.convert(packet.aligned_depth)
                source_color = observed["color"]
                association = {"rgb_source_ns": source_color[0], "rgb_source_domain": source_color[1],
                               "rgb_source_frame": source_color[2]}
                node.publish_image(frames.EXTERNAL, "aligned_depth", aligned, "32FC1", infos["aligned_depth"],
                                   frames.COLOR, timing, association)
                if cloud_rate.ready(timing.stamp_ns):
                    projected = projector.project(packet)
                    stride = node.cloud_stride
                    pixels = projected.pixel_indices
                    keep = ((pixels % aligned.shape[1]) % stride == 0) & ((pixels // aligned.shape[1]) % stride == 0)
                    node.publish_cloud(projected.points.xyz[keep], projected.points.rgb[keep], timing, association)
            if cfg.stereo:
                for key, ir in (("left_ir", packet.left_ir), ("right_ir", packet.right_ir)):
                    if key in stamps:
                        node.publish_image(frames.EXTERNAL, key, ir.image, "mono8", infos[key], profiles[key][1], stamps[key])


def gripper(node):
    import cv2
    from gripper_camera.benchmark import decode
    from gripper_camera.calibration import validate_intrinsics
    from gripper_camera.camera_model import FISHEYE, rectification
    from gripper_camera.settings import DEFAULT_CONFIG, parse_configuration, read_configuration_file, start_configured
    from gripper_camera.v4l2 import BUFFER_ERROR, MONOTONIC, TIMESTAMP_MASK, Camera, find_device

    cv2.setNumThreads(1)
    profile, controls = parse_configuration(read_configuration_file(DEFAULT_CONFIG), allow_factory_defaults=True)
    clock = DeviceClock()
    with Camera(find_device(node.option("gripper_device") or None)) as camera:
        applied = start_configured(camera, profile, controls)
        node.get_logger().info(f"Verified Microdia controls: {applied['verified_controls']}")
        raw_info = messages.info(profile.width, profile.height)
        calibration_path = node.option("gripper_intrinsics")
        maps = None
        if calibration_path:
            model = validate_intrinsics(read_configuration_file(Path(calibration_path)), applied["profile"])
            raw_info = messages.info(profile.width, profile.height, model["camera_matrix"],
                                     model["distortion_coefficients"],
                                     "equidistant" if model["model"] == FISHEYE else "plumb_bob")
            preview = model.get("undistorted_output", {})
            maps, corrected = rectification(model, (profile.width, profile.height),
                                             preview.get("preserve_fov", 0.0), preview.get("crop_valid_center", False))
            rect_info = messages.info(*corrected["image_size_px"], corrected["camera_matrix"], [0.0]*5, "plumb_bob")
        node.static(frames.optical_tf(node.system_stamp(), external=False))
        while not node.stop.is_set():
            packet = camera.read(timeout_ms=100)
            if packet is None:
                continue
            for _ in range(5):
                newer = camera.read(timeout_ms=0)
                if newer is None:
                    break
                node.drop(frames.GRIPPER, "drained_buffers")
                packet = newer
            node.sequence(frames.GRIPPER, "color", packet.sequence)
            if packet.flags & BUFFER_ERROR:
                node.drop(frames.GRIPPER, "error_buffers")
                continue
            domain = "v4l2_monotonic" if packet.flags & TIMESTAMP_MASK == MONOTONIC else "v4l2_unknown"
            stamp = clock.convert(round(packet.driver_seconds * 1e9), domain, packet.sequence, *anchors(node))
            if stamp is None:
                node.drop(frames.GRIPPER, "color_invalid_timestamp")
                continue
            if not node.fresh(frames.GRIPPER, stamp):
                continue
            try:
                bgr = decode(packet.payload, camera.profile, camera.stride)
            except (ValueError, cv2.error):
                node.drop(frames.GRIPPER, "decode_failures")
                continue
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            node.publish_image(frames.GRIPPER, "color", rgb, "rgb8", raw_info, frames.HAND, stamp)
            node.pair(1, stamp)
            if maps:
                rect = cv2.remap(rgb, *maps, cv2.INTER_LINEAR)
                node.publish_image(frames.GRIPPER, "rectified", rect, "rgb8", rect_info, frames.HAND, stamp)

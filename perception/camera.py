"""RealSense frameset acquisition and SDK registration to the RGB image."""

from dataclasses import dataclass
from datetime import datetime, timezone
import math
import time

import numpy as np
import pyrealsense2 as rs

from .emitter import EmitterControl


@dataclass(frozen=True)
class StreamConfig:
    width: int = 640
    height: int = 480
    fps: int = 30
    serial: str | None = None
    stereo: bool = False
    depth_size: tuple[int, int] | None = None
    retain_aligned_depth: bool = False

    def __post_init__(self):
        if min(self.width, self.height, self.fps, *(self.depth_size or ())) <= 0:
            raise ValueError("Resolution and FPS must be positive")


@dataclass(frozen=True)
class Calibration:
    color_intrinsics: rs.intrinsics
    color_to_depth: rs.extrinsics
    depth_scale: float
    native_depth_intrinsics: rs.intrinsics
    left_ir_intrinsics: rs.intrinsics | None
    right_ir_intrinsics: rs.intrinsics | None
    depth_to_ir: tuple[rs.extrinsics, ...] = ()


@dataclass(frozen=True)
class InfraredFrame:
    image: np.ndarray
    frame_number: int
    timestamp_ms: float
    timestamp_domain: rs.timestamp_domain


@dataclass(frozen=True)
class RgbdFrame:
    rgb: np.ndarray
    aligned_depth: np.ndarray
    calibration: Calibration
    rgb_frame_number: int
    depth_frame_number: int
    rgb_timestamp_ms: float
    depth_timestamp_ms: float
    rgb_timestamp_domain: rs.timestamp_domain
    depth_timestamp_domain: rs.timestamp_domain
    raw_depth: np.ndarray
    captured_at: datetime
    left_ir: InfraredFrame | None
    right_ir: InfraredFrame | None
    sdk_aligned_depth: rs.depth_frame | None = None
    arrival_steady_ns: int | None = None
    arrival_wall_ns: int | None = None

    def frame_numbers(self):
        numbers = {"RGB": self.rgb_frame_number, "Depth": self.depth_frame_number}
        if self.left_ir is not None and self.right_ir is not None:
            numbers.update({"Left IR": self.left_ir.frame_number, "Right IR": self.right_ir.frame_number})
        return numbers


def _intrinsics_values(intrinsics):
    return (intrinsics.width, intrinsics.height, intrinsics.fx, intrinsics.fy,
            intrinsics.ppx, intrinsics.ppy, intrinsics.model, tuple(intrinsics.coeffs))


def intrinsics_metadata(intrinsics):
    if intrinsics is None:
        return None
    keys = ("width", "height", "fx", "fy", "ppx", "ppy")
    return {**{key: getattr(intrinsics, key) for key in keys},
            "model": str(intrinsics.model), "coefficients": list(intrinsics.coeffs)}


class RealSenseCamera:
    def __init__(self, config: StreamConfig = StreamConfig()):
        self.config = config
        self._context = rs.context()
        self._pipeline = rs.pipeline(self._context)
        self.emitter = None
        self.device_serial = None
        self._alignment = None
        self._calibration = None

    @property
    def calibration(self) -> Calibration:
        if self._calibration is None:
            raise RuntimeError("The camera is closed")
        return self._calibration

    def __enter__(self):
        if self._calibration is not None:
            raise RuntimeError("The camera is already open")
        device = next((device for device in self._context.query_devices()
                       if not self.config.serial or device.get_info(rs.camera_info.serial_number) == self.config.serial), None)
        if device is None:
            raise RuntimeError("No matching RealSense camera")
        config = self._stream_config(device)
        device_serial = device.get_info(rs.camera_info.serial_number)
        original_emitter = EmitterControl(device.first_depth_sensor()).original
        profile = self._pipeline.start(config)
        try:
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            sensor = profile.get_device().first_depth_sensor()
            scale = sensor.get_depth_scale()
            if not math.isfinite(scale) or scale <= 0:
                raise RuntimeError(f"Invalid depth scale {scale}")
            intrinsics = color.get_intrinsics()
            if intrinsics.model == rs.distortion.modified_brown_conrady:
                raise RuntimeError("The active RGB distortion model does not support SDK deprojection")
            # Initial frames can precede SDK clock synchronization between the sensors.
            for _ in range(5):
                self._pipeline.wait_for_frames(timeout_ms=5000)
            self._alignment = rs.align(rs.stream.color)
            ir_profiles = tuple(profile.get_stream(rs.stream.infrared, index).as_video_stream_profile()
                                for index in (1, 2)) if self.config.stereo else ()
            ir_intrinsics = tuple(ir.get_intrinsics() for ir in ir_profiles) or (None, None)
            self._calibration = Calibration(intrinsics, color.get_extrinsics_to(depth), scale,
                                            depth.get_intrinsics(), *ir_intrinsics,
                                            tuple(depth.get_extrinsics_to(ir) for ir in ir_profiles))
            self.emitter = EmitterControl(sensor, original=original_emitter)
            self.device_serial = device_serial
        except BaseException:
            self._pipeline.stop()
            raise
        return self

    def _stream_config(self, device):
        specs = [(rs.stream.color, 0, rs.format.rgb8), (rs.stream.depth, 0, rs.format.z16)]
        if self.config.stereo:
            specs.extend((rs.stream.infrared, index, rs.format.y8) for index in (1, 2))
        profiles = {spec: set() for spec in specs}
        for sensor in device.query_sensors():
            for profile in sensor.get_stream_profiles():
                key = (profile.stream_type(), profile.stream_index(), profile.format())
                if key in profiles and profile.fps() == self.config.fps:
                    video = profile.as_video_stream_profile()
                    profiles[key].add((video.width(), video.height()))

        rgb_size = (self.config.width, self.config.height)
        if rgb_size not in profiles[specs[0]]:
            raise ValueError(f"RGB {rgb_size} at {self.config.fps} FPS is unsupported. "
                             f"Available sizes at this FPS: {sorted(profiles[specs[0]])}")
        native_sizes = set.intersection(*(profiles[spec] for spec in specs[1:]))
        if not native_sizes or (self.config.depth_size is not None and self.config.depth_size not in native_sizes):
            raise ValueError(f"No matching native depth/IR profile at {self.config.fps} FPS. "
                             f"Available sizes: {sorted(native_sizes)}")
        native_size = self.config.depth_size or min(native_sizes, key=lambda size: (
            abs(size[0] - rgb_size[0]) + abs(size[1] - rgb_size[1]), size
        ))
        cfg = rs.config()
        cfg.enable_device(device.get_info(rs.camera_info.serial_number))
        for spec, size in zip(specs, [rgb_size] + [native_size] * (len(specs) - 1)):
            stream, index, pixel_format = spec
            cfg.enable_stream(stream, index, *size, pixel_format, self.config.fps)
        if not cfg.can_resolve(rs.pipeline_wrapper(self._pipeline)):
            raise ValueError("The SDK cannot open this combination of RGB and native depth/IR profiles")
        return cfg

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._calibration is not None:
            self._calibration = None
            self._alignment = None
            try:
                self.emitter.restore()
            finally:
                self.emitter = None
                self._pipeline.stop()

    def read(self, timeout_ms: int = 5000) -> RgbdFrame:
        calibration = self.calibration
        return self._convert(self._pipeline.wait_for_frames(timeout_ms), calibration)

    def poll(self) -> RgbdFrame | None:
        calibration = self.calibration
        frames = self._pipeline.poll_for_frames()
        return self._convert(frames, calibration) if frames else None

    def _convert(self, frames, calibration: Calibration) -> RgbdFrame:
        arrival_steady_ns, arrival_wall_ns = time.monotonic_ns(), time.time_ns()
        captured_at = datetime.fromtimestamp(arrival_wall_ns / 1e9, timezone.utc)
        raw_depth = frames.get_depth_frame()
        if not frames.get_color_frame() or not raw_depth:
            raise RuntimeError("The SDK frameset lacks RGB or depth")
        aligned = self._alignment.process(frames)
        color = aligned.get_color_frame()
        depth = aligned.get_depth_frame()
        if not color or not depth:
            raise RuntimeError("Depth-to-color alignment did not return both frames")
        rgb = np.array(color.get_data(), copy=True)
        depth_image = np.array(depth.get_data(), copy=True)
        intrinsics = calibration.color_intrinsics
        aligned_intrinsics = depth.profile.as_video_stream_profile().get_intrinsics()
        if (depth_image.shape != (intrinsics.height, intrinsics.width)
                or rgb.shape != (*depth_image.shape, 3)
                or _intrinsics_values(aligned_intrinsics) != _intrinsics_values(intrinsics)):
            raise RuntimeError("Aligned depth does not match the RGB image and intrinsics")
        return RgbdFrame(
            rgb, depth_image, calibration,
            color.get_frame_number(), raw_depth.get_frame_number(),
            color.get_timestamp(), raw_depth.get_timestamp(),
            color.get_frame_timestamp_domain(), raw_depth.get_frame_timestamp_domain(),
            np.array(raw_depth.get_data(), copy=True), captured_at,
            self._infrared(frames, 1), self._infrared(frames, 2),
            depth if self.config.retain_aligned_depth else None, arrival_steady_ns, arrival_wall_ns,
        )

    def _infrared(self, frames, index):
        if not self.config.stereo:
            return None
        ir = frames.get_infrared_frame(index)
        if not ir:
            raise RuntimeError(f"SDK frameset lacks infrared stream {index}")
        return InfraredFrame(np.array(ir.get_data(), copy=True), ir.get_frame_number(),
                             ir.get_timestamp(), ir.get_frame_timestamp_domain())

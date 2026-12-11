#!/usr/bin/env python3
"""Capture RGB and depth from a D435i without starting ROS or the arm."""

import argparse
import sys

import pyrealsense2 as rs


WIDTH, HEIGHT, FPS = 640, 480, 30
D435I_PRODUCT_ID = "0b3a"


def print_frame(label, frame, bytes_per_pixel):
    width, height = frame.get_width(), frame.get_height()
    if (width, height) != (WIDTH, HEIGHT):
        raise RuntimeError(f"{label} returned an unexpected resolution: {width}x{height}")
    if memoryview(frame.get_data()).nbytes < width * height * bytes_per_pixel:
        raise RuntimeError(f"{label} returned an incomplete frame buffer")

    intrinsics = frame.profile.as_video_stream_profile().get_intrinsics()
    print(f"{label}: {width}x{height}, frame {frame.get_frame_number()}")
    print(
        f"  fx={intrinsics.fx:.3f}, fy={intrinsics.fy:.3f}, "
        f"ppx={intrinsics.ppx:.3f}, ppy={intrinsics.ppy:.3f}, "
        f"model={intrinsics.model}, coeffs={intrinsics.coeffs}"
    )


def print_depth_sample(depth):
    for y_offset in (0, -60, 60, -120, 120):
        for x_offset in (0, -80, 80, -160, 160):
            x, y = WIDTH // 2 + x_offset, HEIGHT // 2 + y_offset
            distance = depth.get_distance(x, y)
            if distance > 0:
                print(f"Depth at ({x}, {y}): {distance:.3f} m")
                return
    print("No valid depth measurement at the sampled pixels.")


def capture(serial):
    context = rs.context()
    devices = context.query_devices()
    print(f"RealSense devices detected: {len(devices)}")
    for device in devices:
        if not device.supports(rs.camera_info.product_id):
            continue
        if device.get_info(rs.camera_info.product_id).lower() != D435I_PRODUCT_ID:
            continue
        device_serial = device.get_info(rs.camera_info.serial_number)
        if serial is None or serial == device_serial:
            break
    else:
        description = f"D435i with serial {serial}" if serial else "D435i"
        raise RuntimeError(f"No {description} found")

    print(f"Camera: {device.get_info(rs.camera_info.name)}")
    print(f"Serial: {device_serial}")
    print(f"Firmware: {device.get_info(rs.camera_info.firmware_version)}")

    config = rs.config()
    config.enable_device(device_serial)
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.rgb8, FPS)
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)

    pipeline = rs.pipeline(context)
    pipeline.start(config)
    try:
        for _ in range(15):
            frames = pipeline.wait_for_frames(timeout_ms=5000)
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not depth:
            raise RuntimeError("The camera did not return both RGB and depth frames")
        print_frame("RGB", color, bytes_per_pixel=3)
        print_frame("Depth", depth, bytes_per_pixel=2)
        print_depth_sample(depth)
    finally:
        pipeline.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", help="select a specific D435i by serial number")
    args = parser.parse_args()
    try:
        capture(args.serial)
    except RuntimeError as exc:
        print(f"RealSense smoke test failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

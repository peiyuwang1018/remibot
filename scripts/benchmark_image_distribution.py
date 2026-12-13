#!/usr/bin/env python3
"""Compare typed and serialized Microdia consumers in isolated Humble trials."""

import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from benchmark_perception import ns, process_tree


def transport_profile(path, mode):
    if mode == "default":
        return
    types = ("UDPv4",) if mode == "udp" else ("UDPv4", "SHM")
    descriptors = []
    for kind in types:
        segment = "<segment_size>33554432</segment_size><port_queue_capacity>128</port_queue_capacity>" if kind == "SHM" else ""
        descriptors.append(f"<transport_descriptor><transport_id>{kind}</transport_id>"
                           f"<type>{kind}</type>{segment}</transport_descriptor>")
    enabled = "".join(f"<transport_id>{kind}</transport_id>" for kind in types)
    path.write_text(f'''<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>{"".join(descriptors)}</transport_descriptors>
  <participant profile_name="remibot_benchmark" is_default_profile="true">
    <rtps><userTransports>{enabled}</userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
''')
    for key in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        os.environ[key] = str(path.resolve())


def summarize_tree(before, after, duration):
    pids = before.keys() & after.keys()
    cpu = sum(after[p]["cpu_ticks"] - before[p]["cpu_ticks"] for p in pids)
    return dict(cpu_percent_one_core=100 * cpu/os.sysconf("SC_CLK_TCK")/duration,
                end_rss_mib=sum(after[p]["rss_mib"] for p in pids),
                processes=[after[p]["name"] for p in sorted(pids)])


def trial(args):
    topic = {"raw": "gripper_camera/color/image_raw", "ai": "gripper_camera/ai/image_raw",
             "native": "gripper_camera/color/image_raw/compressed",
             "reencode": "gripper_camera/color/image_raw/compressed"}[args.output_mode]
    compressed = topic.endswith("/compressed")
    kind = CompressedImage if compressed else Image
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    is_cpp = args.reader.startswith("cpp")
    serialized = args.reader.endswith("cdr")
    rclpy.init(args=[])
    node = rclpy.create_node("distribution_probe")
    latest = {"health": {}, "observer": {}}
    sample = dict(count=0, bytes=0, invalid=0, monotonic_errors=0, ages=[])
    enabled = False
    last_stamp = 0
    observer_windows = []
    observer_stamps = {}

    def observe(msg):
        nonlocal last_stamp
        if not enabled:
            return
        if serialized:
            payload = msg
            stamp = None
            valid = bool(payload)
        else:
            payload = msg.data
            stamp = ns(msg.header.stamp)
            valid = ((len(payload) >= 2 and payload[0] == 255 and payload[1] == 216) if compressed
                     else msg.encoding == "rgb8" and len(payload) == msg.height*msg.step)
        if stamp is not None:
            sample["monotonic_errors"] += stamp <= last_stamp
            last_stamp = stamp
            sample["ages"].append((time.time_ns()-stamp)/1e6)
        sample["count"] += 1
        sample["bytes"] += len(payload)
        sample["invalid"] += not valid
        if args.delay_ms:
            time.sleep(args.delay_ms/1000)

    def store(category, message):
        for status in message.status:
            values = {v.key:v.value for v in status.values}
            latest[category][status.name] = values
            if category == "observer":
                observer_stamps[status.name] = ns(message.header.stamp)
                if enabled and status.name == topic and "age_samples_ms" in values:
                    observer_windows.extend(float(v) for v in values["age_samples_ms"].split(","))

    node.create_subscription(DiagnosticArray, "camera_diagnostics", lambda m: store("health", m), qos)
    node.create_subscription(DiagnosticArray, "perception_observer/diagnostics",
                             lambda m: store("observer", m), qos)
    if not is_cpp:
        node.create_subscription(kind, topic, observe, qos, raw=serialized)
    width, height = args.size
    launch = ["ros2", "launch", "remibot_perception_cpp", "perception_cpp.launch.py", "external:=false",
              "source:=synthetic", f"layout:={args.layout}", f"workspace:={args.workspace}", "executor:=single",
              f"ipc:={str(args.ipc).lower()}", f"observer:={str(args.internal).lower()}"]
    if args.dual:
        launch[4] = "external:=true"
        launch.extend(("aligned_depth:=false", "native_depth:=false", "cloud_hz:=0"))
    if args.output_mode == "ai":
        launch.extend((f"ai_width:={width}", f"ai_height:={height}"))
    if compressed:
        launch.append("compressed:=true")
        if not args.baseline_prefix:
            launch.append(f"native_mjpeg:={str(args.output_mode == 'native').lower()}")
    if not args.baseline_prefix and args.output_mode != "raw":
        launch.append("gripper_raw:=false")

    def start(command, log):
        return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)

    args.output.mkdir(parents=True, exist_ok=True)
    tag = args.tag
    prefix = args.baseline_prefix
    publisher_cmd = (["bash", "-c",
        'source /opt/ros/humble/setup.bash; AMENT_PREFIX_PATH= COLCON_PREFIX_PATH= LD_LIBRARY_PATH= PYTHONPATH= exec bash -c \'source /opt/ros/humble/setup.bash; source "$1/setup.bash"; shift; exec "$@"\' benchmark "$@"',
        "benchmark", str(prefix), *launch] if prefix else launch)
    children = []
    publishers = []
    readers = []
    with (args.output/f"{tag}.log").open("w") as log:
        try:
            publisher = start(publisher_cmd, log)
            children.append(publisher)
            publishers.append(publisher.pid)
            if is_cpp:
                observer = start(["ros2", "run", "remibot_perception_cpp", "image_observer", "--ros-args",
                                  "-p", "topics:="+json.dumps([topic]), "-p", f"delay_ms:={args.delay_ms}",
                                  "-p", "serialized:="+str(serialized).lower(), "-p", "sample_ages:=true"], log)
                children.append(observer)
                readers.append(observer.pid)
            for i in range(args.other_readers):
                observer = start(["ros2", "run", "remibot_perception_cpp", "image_observer", "--ros-args",
                                  "-r", f"__node:=extra_reader_{i}", "-r",
                                  f"perception_observer/diagnostics:=extra_reader_{i}/diagnostics",
                                  "-p", "topics:="+json.dumps([topic])], log)
                children.append(observer)
                readers.append(observer.pid)
            spin(args.warmup)
            first = latest["observer"].get(topic, {}).copy()
            observer_start = observer_stamps.get(topic, 0)
            before_pub, before_reader = process_tree(publishers), process_tree(readers)
            start_at, self_cpu = time.monotonic(), time.process_time()
            enabled = True
            spin(args.seconds)
            duration = time.monotonic()-start_at
            python_cpu = 100*(time.process_time()-self_cpu)/duration
            last = latest["observer"].get(topic, {})
            pub = summarize_tree(before_pub, process_tree(publishers), duration)
            reader = summarize_tree(before_reader, process_tree(readers), duration)
            if publisher.poll() is not None:
                raise RuntimeError(f"Publisher exited; see {tag}.log")
        finally:
            for child in reversed(children):
                if child.poll() is None:
                    os.killpg(child.pid, signal.SIGINT)
                    try:
                        child.wait(10)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL)
                        child.wait()
            node.destroy_node()
            rclpy.try_shutdown()
    stages = latest["health"]
    if is_cpp:
        if not last or not first:
            raise RuntimeError(f"C++ observer did not report samples; see {tag}.log")
        n = int(last["received"])-int(first["received"])
        dt = (observer_stamps[topic]-observer_start)/1e9
        payload = (int(last["received_bytes"])-int(first["received_bytes"]))/dt/1e6
        result = dict(fps=n/dt, payload_MB_s=payload, frames=n,
                      age_p50_ms=float(np.percentile(observer_windows,50)) if observer_windows else None,
                      age_p95_ms=float(np.percentile(observer_windows,95)) if observer_windows else None,
                      age_max_ms=max(observer_windows) if observer_windows else None,
                      invalid_frames=int(last["invalid_frames"]), intra_process_received=int(last["intra_process_received"]))
    else:
        ages = sample["ages"]
        result = dict(fps=sample["count"]/duration, payload_MB_s=sample["bytes"]/duration/1e6,
                      frames=sample["count"],
                      age_p50_ms=float(np.percentile(ages,50)) if ages else None,
                      age_p95_ms=float(np.percentile(ages,95)) if ages else None,
                      age_max_ms=max(ages) if ages else None, invalid_frames=sample["invalid"],
                      monotonic_errors=sample["monotonic_errors"])
    if not result["frames"] or result["invalid_frames"] or result.get("monotonic_errors"):
        raise RuntimeError(f"Invalid or missing image reception; see {tag}.log")
    record = dict(tag=tag, reader=args.reader, output_mode=args.output_mode, layout=args.layout, ipc=args.ipc,
                  transport=args.transport, other_readers=args.other_readers, ai_size=args.size, source="synthetic",
                  baseline=bool(prefix), seconds=duration, dual=args.dual, publisher_command=launch,
                  external_observer_cpu=reader, launched_cpu=pub, probe_cpu_percent_one_core=python_cpu,
                  subscriber=result, publisher_stages=stages,
                  internal_observer=latest["observer"] if args.internal else {})
    (args.output/f"{tag}.json").write_text(json.dumps(record, indent=2, allow_nan=False)+"\n")
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tag", default="trial")
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--baseline-prefix", type=Path)
    parser.add_argument("--reader", choices=("python", "python-cdr", "cpp", "cpp-cdr"), default="python")
    parser.add_argument("--output-mode", choices=("raw", "ai", "native", "reencode"), default="raw")
    parser.add_argument("--size", type=int, nargs=2, default=[640,360])
    parser.add_argument("--layout", choices=("shared", "split", "standalone", "hybrid"), default="shared")
    parser.add_argument("--ipc", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--internal", action="store_true")
    parser.add_argument("--dual", action="store_true")
    parser.add_argument("--delay-ms", type=int, default=0)
    parser.add_argument("--other-readers", type=int, choices=range(5), default=0)
    parser.add_argument("--transport", choices=("default", "udp", "shm_udp"), default="default")
    parser.add_argument("--warmup", type=float, default=5)
    parser.add_argument("--seconds", type=float, default=6)
    parser.add_argument("--summarize", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.summarize:
        rows = []
        for path in sorted(args.output.glob("*.json")):
            item = json.loads(path.read_text())
            rows.append({**{k:item[k] for k in ("tag","reader","output_mode","layout","ipc","transport","baseline","dual")},
                         "width":item["ai_size"][0], "height":item["ai_size"][1],
                         **item["subscriber"], "publisher_tree_cpu_pct":item["launched_cpu"]["cpu_percent_one_core"],
                         "publisher_tree_rss_mib":item["launched_cpu"]["end_rss_mib"],
                         "subscriber_tree_cpu_pct":item["external_observer_cpu"]["cpu_percent_one_core"],
                         "python_probe_cpu_pct":item["probe_cpu_percent_one_core"]})
        fields = list(dict.fromkeys(k for row in rows for k in row))
        with (args.output/"distribution.csv").open("w", newline="") as file:
            csv.DictWriter(file, fieldnames=fields).writeheader()
            csv.DictWriter(file, fieldnames=fields).writerows(rows)
        return
    if not 1 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 232 or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("Use an isolated nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1")
    if args.internal and args.reader.startswith("cpp"):
        parser.error("Use a Python external probe when observing both the internal and external paths")
    if args.warmup < 2 or args.seconds < 2 or args.delay_ms < 0:
        parser.error("Use at least two seconds for each window and nonnegative delay")
    transport_profile(args.output/f"{args.tag}.xml", args.transport)
    trial(args)


if __name__ == "__main__":
    main()

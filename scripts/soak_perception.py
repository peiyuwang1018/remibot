#!/usr/bin/env python3
"""Write bounded per-window perception observations while a launch runs independently."""

import argparse
from collections import defaultdict, deque
import csv
import json
import multiprocessing as mp
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, PointCloud2

from benchmark_perception import ns


def stress(mode):
    if mode == "cpu":
        index = 1
        while True:
            index = (index * 48271) % 2147483647
    else:
        source = np.full(32 * 2**20, 193, np.uint8)
        target = np.empty_like(source)
        while True:
            np.copyto(target, source)


def process_snapshot(pid):
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        fields = raw[raw.rindex(")") + 2:].split()
        return int(fields[11]) + int(fields[12]), int(fields[17]), int(fields[21]) * os.sysconf("SC_PAGE_SIZE") / 2**20
    except (OSError, ValueError, IndexError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=600)
    parser.add_argument("--window", type=float, default=30)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--topics", nargs="+", default=[
        "external_camera/color/image_raw", "external_camera/depth/image",
        "external_camera/aligned_depth/image", "external_camera/points", "gripper_camera/ai/image_raw"])
    parser.add_argument("--launch", action="append", default=[], metavar="KEY:=VALUE",
                        help="Start and stop the C++ camera launch in this run's ROS context")
    parser.add_argument("--launch-warmup", type=float, default=0.0)
    parser.add_argument("--diagnostics-only", action="store_true")
    parser.add_argument("--qos-depth", type=int, default=5)
    parser.add_argument("--delay-ms", type=float, default=0)
    parser.add_argument("--pause-at", type=float)
    parser.add_argument("--pause-seconds", type=float, default=1)
    parser.add_argument("--reconnect-at", type=float)
    parser.add_argument("--cpu-workers", type=int, default=0)
    parser.add_argument("--memory-workers", type=int, default=0)
    args = parser.parse_args()
    if args.seconds <= 0 or args.window <= 0 or args.delay_ms < 0 or args.launch_warmup < 0:
        parser.error("Use positive durations and a nonnegative callback delay")
    if not 1 <= args.qos_depth <= 32:
        parser.error("Use an image QoS depth between 1 and 32")
    if min(args.cpu_workers, args.memory_workers) < 0 or max(args.cpu_workers, args.memory_workers) > 16:
        parser.error("Use 0–16 workers of each kind")
    if args.diagnostics_only:
        args.topics = []
    if args.launch and (not 1 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 232 or
                        os.environ.get("ROS_LOCALHOST_ONLY") != "1"):
        parser.error("Use an isolated nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1")
    args.output.mkdir(parents=True, exist_ok=True)
    workers = [mp.Process(target=stress, args=(mode,), daemon=True)
               for mode, count in (("cpu", args.cpu_workers), ("memory", args.memory_workers)) for _ in range(count)]
    for worker in workers:
        worker.start()
    rclpy.init(args=[])
    node = rclpy.create_node("perception_soak")
    start = time.monotonic()
    before = start
    counts, payload, aged, monotonic = defaultdict(int), defaultdict(int), {}, {}
    reorder = defaultdict(int)
    states, rates, process_ids, prior_proc = {}, {}, set(), {}
    process_hosts = {}
    health_keys = defaultdict(int)
    subscriptions = {}
    image_qos = QoSProfile(depth=args.qos_depth, reliability=ReliabilityPolicy.BEST_EFFORT)
    paused = disconnected = rejoined = False
    only = next((topic for topic in args.topics if topic.startswith("gripper_camera")), (args.topics[-1] if args.topics else None))

    def record(topic, message):
        nonlocal paused
        received = time.time_ns()
        stamp = ns(message.header.stamp)
        counts[topic] += 1
        payload[topic] += len(message.data)
        if stamp <= monotonic.get(topic, 0):
            reorder[topic] += 1
        monotonic[topic] = stamp
        aged.setdefault(topic, deque(maxlen=4096)).append((received-stamp)/1e6)
        if topic == only:
            elapsed = time.monotonic() - start
            if args.pause_at is not None and not paused and elapsed >= args.pause_at:
                paused = True
                time.sleep(args.pause_seconds)
            if args.delay_ms:
                time.sleep(args.delay_ms/1000)

    def subscribe(topic):
        kind = (CompressedImage if topic.endswith("/compressed") else
                PointCloud2 if topic.endswith("/points") else Image)
        subscriptions[topic] = node.create_subscription(
            kind, topic, lambda msg, name=topic: record(name, msg), image_qos)

    def diag(message):
        for status in message.status:
            values = {value.key: value.value for value in status.values}
            if status.name == "process" and "pid" in values:
                pid = int(values["pid"])
                process_ids.add(pid)
                process_hosts[pid] = values
            if status.name.startswith(("external_camera/", "gripper_camera/")) and "fps" in values:
                rates[status.name] = values
            if status.name in ("external_camera", "gripper_camera", "perception"):
                state = values.get("state")
                if state and state != states.get(status.name, {}).get("state"):
                    health_keys[f"{status.name}:{state}"] += 1
                states[status.name] = values

    for topic in args.topics:
        subscribe(topic)
    node.create_subscription(DiagnosticArray, "camera_diagnostics", diag, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, "perception_health", diag, qos_profile_sensor_data)
    fields = ("elapsed_s", "window_s", "topic", "frames", "fps", "MB_s", "age_p50_ms",
              "age_p95_ms", "age_max_ms", "reordered_total", "process_cpu_pct", "rss_mib", "threads")
    windows = 0
    child = None
    launch_log = None
    try:
        if args.launch:
            launch_log = (args.output/"launch.log").open("w")
            child = subprocess.Popen(
                ["ros2", "launch", "remibot_perception_cpp", "perception_cpp.launch.py", *args.launch],
                stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
            until = time.monotonic() + args.launch_warmup
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.1)
            start = before = time.monotonic()
            counts.clear()
            payload.clear()
            aged.clear()
            monotonic.clear()
            reorder.clear()
        with (args.output/"windows.csv").open("w", newline="") as file, (args.output/"health.jsonl").open("w") as health:
            output = csv.DictWriter(file, fieldnames=fields)
            output.writeheader()
            end = start + args.seconds
            while before < end and rclpy.ok():
                until = min(before + args.window, end)
                while time.monotonic() < until and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    elapsed = time.monotonic()-start
                    if only is not None and args.reconnect_at is not None and elapsed >= args.reconnect_at and not disconnected:
                        node.destroy_subscription(subscriptions.pop(only))
                        disconnected = True
                    if disconnected and not rejoined and elapsed >= args.reconnect_at + args.pause_seconds:
                        subscribe(only)
                        rejoined = True
                if child and child.poll() is not None:
                    raise RuntimeError(f"Camera launch exited with code {child.returncode}; see launch.log")
                current = time.monotonic()
                dt = current-before
                procs = {pid: snapshot for pid in process_ids if (snapshot := process_snapshot(pid))}
                stable = procs.keys() & prior_proc.keys()
                cpu = sum(procs[pid][0]-prior_proc[pid][0] for pid in stable)/os.sysconf("SC_CLK_TCK")/dt*100
                common = dict(elapsed_s=round(current-start, 3), window_s=round(dt,3),
                              process_cpu_pct=round(cpu,2) if stable else None,
                              rss_mib=round(sum(p[2] for p in procs.values()),2),
                              threads=sum(p[1] for p in procs.values()))
                for topic in args.topics:
                    ages = aged.get(topic)
                    p50, p95 = (np.percentile(ages, [50,95]).tolist() if ages else (None,None))
                    output.writerow(dict(**common, topic=topic, frames=counts[topic], fps=counts[topic]/dt,
                                         MB_s=payload[topic]/dt/1e6, age_p50_ms=p50, age_p95_ms=p95,
                                         age_max_ms=max(ages) if ages else None, reordered_total=reorder[topic]))
                health.write(json.dumps({**common, "health": states, "process_snapshots": procs,
                                         "process_diagnostics": process_hosts, "stages": rates})+"\n")
                file.flush()
                health.flush()
                counts.clear()
                payload.clear()
                aged.clear()
                windows += 1
                prior_proc, before = procs, current
    finally:
        if child and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
        if launch_log:
            launch_log.close()
        for worker in workers:
            worker.terminate()
            worker.join()
        node.destroy_node()
        rclpy.try_shutdown()
        (args.output/"run.json").write_text(json.dumps({
            "requested_seconds": args.seconds, "elapsed_seconds": time.monotonic()-start,
            "windows": windows, "arguments": vars(args) | {"output": str(args.output)},
            "state_transitions_observed": dict(health_keys), "paused": paused,
            "subscriber_disconnected": disconnected, "subscriber_reconnected": rejoined,
        }, indent=2)+"\n")


if __name__ == "__main__":
    main()

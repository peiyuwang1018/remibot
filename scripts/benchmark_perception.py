#!/usr/bin/env python3
"""Measure equivalent synthetic transport workloads or explicitly selected camera runs."""

import argparse
from collections import defaultdict, deque
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2

WORKLOADS = {
    "rgb": dict(gripper=False, depth=False, aligned_depth=False),
    "depth": dict(gripper=False, rgb=False, aligned_depth=False),
    "rgbd": dict(gripper=False, aligned_depth=False),
    "aligned": dict(gripper=False),
    "cloud": dict(gripper=False, cloud_hz=5.0),
    "ir": dict(gripper=False, infrared=True, aligned_depth=False),
    "jpeg": dict(external=False),
    "dual": dict(aligned_depth=False),
    "all": dict(infrared=True, cloud_hz=5.0),
    "demand": dict(infrared=True, cloud_hz=5.0, demand_driven=True),
    "compressed": dict(external=False, compressed=True),
}


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def process_tree(roots):
    """Linux process snapshot. RSS sums count shared pages once per process."""
    seen, snapshot = set(), {}
    pending = list(roots)
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        seen.add(pid)
        base = Path(f"/proc/{pid}")
        try:
            raw = (base/"stat").read_text()
            split = raw.rindex(")")
            fields = raw[split+2:].split()
            snapshot[pid] = {"name": raw[raw.index("(")+1:split],
                             "cpu_ticks": int(fields[11])+int(fields[12]),
                             "rss_mib": int(fields[21])*os.sysconf("SC_PAGE_SIZE")/2**20}
            for child_file in base.glob("task/*/children"):
                pending.extend(int(child) for child in child_file.read_text().split())
        except (OSError, ValueError, IndexError):
            continue
    return snapshot


class Probe:
    def __init__(self, names):
        self.node = rclpy.create_node("phase1_benchmark_subscriber")
        self.enabled = False
        self.images = defaultdict(lambda: {"count": 0, "bytes": 0, "age_ms": [], "reordered": 0,
                                         "geometry_errors": 0, "first": None, "last": None})
        self.infos = defaultdict(lambda: deque(maxlen=32))
        self.frames = defaultdict(lambda: deque(maxlen=32))
        self.matches = defaultdict(int)
        self.diagnostics = []
        self.sync_ms = []
        for name in names:
            camera, stream = name.split("/")
            if stream == "points":
                self.subscribe(PointCloud2, name, lambda m, n=name: self.frame(n, m))
            elif stream == "compressed":
                self.subscribe(CompressedImage, camera+"/color/image_raw/compressed",
                               lambda m, n=name: self.frame(n, m))
            else:
                ending = {"depth": "image", "aligned_depth": "image", "rectified": "image_rect"}.get(stream, "image_raw")
                self.subscribe(Image, f"{name}/{ending}", lambda m, n=name: self.frame(n, m))
                self.subscribe(CameraInfo, f"{name}/camera_info", lambda m, n=name: self.info(n, m))
        self.subscribe(DiagnosticArray, "camera_diagnostics", lambda m: self.diag("camera", m))
        self.subscribe(DiagnosticArray, "perception_observer/diagnostics", lambda m: self.diag("observer", m))
        self.subscribe(DiagnosticArray, "camera_sync", lambda m: self.diag("sync", m))

    def subscribe(self, kind, topic, callback):
        self.node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def info(self, name, msg):
        if not self.enabled:
            return
        key = (ns(msg.header.stamp), msg.header.frame_id, msg.width, msg.height)
        if key in self.frames[name]:
            self.matches[name] += 1
        self.infos[name].append(key)

    def frame(self, name, msg):
        if not self.enabled:
            return
        now = time.monotonic()
        stamp = ns(msg.header.stamp)
        row = self.images[name]
        if row["last"] is not None and stamp <= row["last_stamp"]:
            row["reordered"] += 1
        if row["first"] is None:
            row["first"] = now
        row.update(last=now, last_stamp=stamp)
        row["count"] += 1
        row["bytes"] += len(msg.data)
        row["age_ms"].append((time.time_ns() - stamp) / 1e6)
        if isinstance(msg, Image):
            bpp = {"rgb8": 3, "mono8": 1, "32FC1": 4}.get(msg.encoding)
            if bpp is None or msg.step != msg.width*bpp or len(msg.data) != msg.step*msg.height:
                row["geometry_errors"] += 1
            key = (stamp, msg.header.frame_id, msg.width, msg.height)
            if key in self.infos[name]:
                self.matches[name] += 1
            self.frames[name].append(key)
        elif isinstance(msg, PointCloud2):
            if msg.point_step != 16 or msg.row_step != len(msg.data) or msg.row_step != 16*msg.width:
                row["geometry_errors"] += 1

    def diag(self, kind, msg):
        if not self.enabled:
            return
        if kind == "sync":
            for status in msg.status:
                values = {v.key: v.value for v in status.values}
                if "gripper_minus_external_ms" in values:
                    self.sync_ms.append(float(values["gripper_minus_external_ms"]))
            return
        self.diagnostics.append({
            "kind": kind, "stamp_ns": ns(msg.header.stamp),
            "status": {s.name: {v.key: v.value for v in s.values} for s in msg.status},
        })

    def run(self, warmup, duration, process_roots):
        deadline = time.monotonic() + warmup
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.enabled = True
        before = process_tree(process_roots)
        started = time.monotonic()
        subscriber_cpu = time.process_time()
        while time.monotonic() < started + duration:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        seconds = time.monotonic() - started
        subscriber_cpu = (time.process_time()-subscriber_cpu)/seconds*100
        after = process_tree(process_roots)
        stable = before.keys() & after.keys()
        measured = {pid: {**after[pid], "cpu_percent_one_core":
                          (after[pid]["cpu_ticks"]-before[pid]["cpu_ticks"])/os.sysconf("SC_CLK_TCK")/seconds*100}
                    for pid in stable}
        tree = {"processes": measured, "unstable_pids": sorted(before.keys() ^ after.keys()),
                "cpu_percent_one_core": sum(stat["cpu_percent_one_core"] for stat in measured.values()),
                "end_rss_mib": sum(stat["rss_mib"] for stat in measured.values()),
                "external_probe_cpu_percent_one_core": subscriber_cpu}
        stats = {}
        for name, row in self.images.items():
            n = row["count"]
            stats[name] = {
                "frames": n, "fps": (n-1)/(row["last"]-row["first"]) if n > 1 else None,
                "payload_MB_s": row["bytes"]/seconds/1e6, "reordered": row["reordered"],
                "matching_camera_info": self.matches.get(name), "geometry_errors": row["geometry_errors"],
                "subscriber_age_p95_ms": float(np.percentile(row["age_ms"], 95)),
            }
        grouped = defaultdict(list)
        for msg in self.diagnostics:
            for name, values in msg["status"].items():
                key = "pid_"+values["pid"] if name == "process" else f'{msg["kind"]}:{name}'
                grouped[key].append(values)
        processes = {key: {"median_cpu_percent_one_core": float(np.median(
            [float(v["cpu_percent_one_core"]) for v in values])),
            "peak_rss_mib": max(float(v["peak_rss_mib"]) for v in values)}
            for key, values in grouped.items() if key.startswith("pid_")}
        observer = {key.split(":", 1)[1]: values[-1] for key, values in grouped.items()
                    if key.startswith("observer:")}
        return {"elapsed_seconds": seconds, "subscriber": stats, "processes": processes, "launched_process_tree": tree,
                "sum_camera_process_median_cpu_percent_one_core": sum(
                    v["median_cpu_percent_one_core"] for v in processes.values()) if processes else None,
                "sum_camera_process_peak_rss_mib": sum(v["peak_rss_mib"] for v in processes.values()) if processes else None,
                "observer_last_counters": observer,
                "sync": {"pairs": len(self.sync_ms), "median_ms": float(np.median(self.sync_ms)) if self.sync_ms else None,
                         "absolute_p95_ms": float(np.percentile(np.abs(self.sync_ms), 95)) if self.sync_ms else None},
                "diagnostic_samples": self.diagnostics}


def workload(name):
    return dict(dict(external=True, gripper=True, rgb=True, depth=True, native_depth=True, aligned_depth=True,
                     cloud_hz=0.0, infrared=False, demand_driven=False, compressed=False), **WORKLOADS[name])


def selected_workload(args):
    cfg = workload(args.profile)
    if args.without_ir:
        cfg["infrared"] = False
    if args.without_cloud:
        cfg["cloud_hz"] = 0.0
    return cfg


def requested(cfg, name):
    streams = []
    if cfg["external"]:
        for enabled, stream in ((cfg["rgb"], "color"), (cfg["depth"] and cfg["native_depth"], "depth"),
                                (cfg["infrared"], "left_ir"), (cfg["infrared"], "right_ir"),
                                (cfg["aligned_depth"] and name != "demand", "aligned_depth"),
                                (cfg["cloud_hz"] and name != "demand", "points")):
            if enabled:
                streams.append("external_camera/"+stream)
    if cfg["gripper"]:
        streams.append("gripper_camera/color")
        if cfg["compressed"]:
            streams.append("gripper_camera/compressed")
    return streams


def render_flag(value):
    return str(value).lower() if isinstance(value, bool) else str(value)


def launch_command(args, selected, cfg):
    if selected == "A":
        if args.source == "physical":
            return ["ros2", "launch", "remibot_perception", "cameras.launch.py",
                    f"workspace:={args.workspace}", f"external_fps:={args.fps}",
                    f"infrared:={render_flag(cfg['infrared'])}", f"cloud_hz:={cfg['cloud_hz']}", *args.extra]
        opts = [flag for flag, enabled in (("--without-ir", args.without_ir),
                                           ("--without-cloud", args.without_cloud)) if enabled]
        return [sys.executable, __file__, "--reference", "--profile", args.profile, "--fps", str(args.fps), *opts]
    layout = {"B": "standalone", "C": "shared", "D": "shared"}[selected]
    options = dict(cfg, source=args.source, layout=layout, ipc=selected == "D", observer=args.profile != "demand",
                   fps=args.fps, workspace=args.workspace)
    return ["ros2", "launch", "remibot_perception_cpp", "perception_cpp.launch.py",
            *(f"{key}:={render_flag(value)}" for key, value in options.items()), *args.extra]


def run_one(args, selected, out):
    cfg = selected_workload(args)
    command = launch_command(args, selected, cfg)
    name = f"{args.source}_{args.profile}_{selected}"
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1", PYTHONDONTWRITEBYTECODE="1",
               OPENCV_FOR_THREADS_NUM="1", OPENBLAS_NUM_THREADS="1")
    env["PYTHONPATH"] = os.pathsep.join([str(args.workspace), str(args.workspace/"src/remibot_perception"),
                                       env.get("PYTHONPATH", "")])
    rclpy.init(args=[])
    topics = list(dict.fromkeys(requested(cfg, args.profile) + args.subscribe))
    probe = Probe(topics)
    with (out / f"{name}.log").open("w", encoding="utf-8") as log:
        proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        observer = None
        try:
            if selected == "A" and args.profile != "demand":
                internal_equivalent = [t+("/image_raw" if t.endswith("/color") else "/image")
                                       for t in requested(cfg, args.profile)
                                       if t.endswith(("/color", "/depth", "/aligned_depth"))]
                observer = subprocess.Popen(["ros2", "run", "remibot_perception_cpp", "image_observer", "--ros-args",
                                             "-p", "topics:="+json.dumps(internal_equivalent)],
                                            stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            result = probe.run(args.warmup, args.seconds, [proc.pid] + ([observer.pid] if observer else []))
            if proc.poll() is not None:
                raise RuntimeError(f"ROS launch exited early; see {name}.log")
        finally:
            for child in (observer, proc):
                if child and child.poll() is None:
                    os.killpg(child.pid, signal.SIGINT)
                    try:
                        child.wait(10)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL)
                        child.wait()
            probe.node.destroy_node()
            rclpy.shutdown()
    result.update(configuration=selected, source=args.source, profile=args.profile, command=command,
                  warmup_seconds=args.warmup, source_fps_setting=args.fps, requested_topics=topics)
    (out / f"{name}.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    missing = set(result["requested_topics"])-result["subscriber"].keys()
    if missing:
        raise RuntimeError(f"Missing expected topics {sorted(missing)}; see {name}.log")
    if any(v["geometry_errors"] or v["reordered"] for v in result["subscriber"].values()):
        raise RuntimeError(f"Malformed or out-of-order camera data; see {name}.json")
    return result


def synthetic_reference(args):
    """Drive the existing Python publisher, conversion, timing and DDS paths with synthetic frames."""
    from remibot_perception import frames, messages
    from remibot_perception.nodes import CameraNode
    from remibot_perception.physical import AlignedMetricDepth
    from remibot_perception.timing import PublicationRate, SampleTime

    cv2.setNumThreads(1)
    cfg = selected_workload(args)
    rclpy.init(args=[])
    node = CameraNode()
    node.enabled = []
    if cfg["external"]:
        node.enabled.append(frames.EXTERNAL)
        for name in requested(cfg, args.profile):
            if name.startswith(frames.EXTERNAL) and not name.endswith("/points"):
                node.declare_stream(*name.split("/"))
        if cfg["cloud_hz"] and args.profile != "demand":
            node.point_pub = node.create_publisher(PointCloud2, f"{frames.EXTERNAL}/points", qos_profile_sensor_data)
            node.stamp_pub = node.create_publisher(DiagnosticArray, f"{frames.EXTERNAL}/points/timing", qos_profile_sensor_data)
    if cfg["gripper"]:
        node.enabled.append(frames.GRIPPER)
        node.declare_stream(frames.GRIPPER, "color")

    def paced():
        period = round(1e9/args.fps)
        target = time.monotonic_ns()
        index = 0
        while not node.stop.is_set():
            now = time.monotonic_ns()
            if now < target:
                node.stop.wait((target-now)/1e9)
                continue
            missed = (now-target)//period
            index += missed
            target += missed*period
            stamp = SampleTime(target, "v4l2_monotonic", index, time.time_ns()-(now-target), target, "synthetic")
            target += period
            index += 1
            yield stamp

    def pattern(width, height):
        y, x = np.indices((height,width))
        return np.stack((x//8, y//8, (x+y)//16), axis=-1).astype(np.uint8)

    def external():
        rgb = pattern(640, 480)
        y, x = np.indices(rgb.shape[:2])
        raw = np.where(x%19 == 0, 0, 800+x%97+y%31).astype(np.uint16)
        ir = np.full_like(raw, 88, dtype=np.uint8)
        info = messages.info(640, 480, [[605,0,320],[0,605,240],[0,0,1]], [0]*5, "plumb_bob")
        calibr = SimpleNamespace(color_to_depth=SimpleNamespace(rotation=[1,0,0,0,1,0,0,0,1],
                                                                 translation=[0,0,0]), depth_scale=0.001)
        converted = AlignedMetricDepth(info, calibr)
        frame_map = {"color": frames.COLOR, "depth": frames.DEPTH, "aligned_depth": frames.COLOR,
                     "left_ir": frames.LEFT_IR, "right_ir": frames.RIGHT_IR}
        limit = PublicationRate(round(1e9/cfg["cloud_hz"]) if cfg["cloud_hz"] else 0)
        for stamp in paced():
            arrays = {}
            if cfg["rgb"]:
                arrays["color"] = rgb, "rgb8"
            if cfg["depth"] and cfg["native_depth"]:
                z = raw.astype(np.float32) * 0.001
                z[raw == 0] = np.nan
                arrays["depth"] = z, "32FC1"
            if (frames.EXTERNAL, "aligned_depth") in node.image_pubs:
                arrays["aligned_depth"] = converted.convert(raw), "32FC1"
            if cfg["infrared"]:
                arrays["left_ir"] = arrays["right_ir"] = ir, "mono8"
            for name, (pixels, encoding) in arrays.items():
                node.sequence(frames.EXTERNAL, name, stamp.frame_number)
                node.publish_image(frames.EXTERNAL, name, pixels, encoding, info, frame_map[name], stamp)
                if name == "color":
                    node.pair(0, stamp)
            if node.point_pub and limit.ready(stamp.stamp_ns):
                # Full-grid projection then stride for an identity-registered workload.
                z = arrays["aligned_depth"][0]
                cloud = np.stack(((x-320)*z/605, (y-240)*z/605, z), axis=-1)
                keep = np.isfinite(z) & (x%2 == 0) & (y%2 == 0)
                node.publish_cloud(cloud[keep], rgb[keep], stamp)

    def gripper():
        picture = cv2.cvtColor(pattern(1920,1080), cv2.COLOR_RGB2BGR)
        _, jpeg = cv2.imencode(".jpg", picture)
        info = messages.info(1920,1080)
        for stamp in paced():
            node.sequence(frames.GRIPPER, "color", stamp.frame_number)
            image = cv2.cvtColor(cv2.imdecode(jpeg, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
            node.publish_image(frames.GRIPPER, "color", image, "rgb8", info, frames.HAND, stamp)
            node.pair(1, stamp)

    for target, enabled in ((external, cfg["external"]), (gripper, cfg["gripper"])):
        if enabled:
            node.spawn(lambda _node, job=target: job())
    timer = node.create_timer(1, node.diagnostics)
    try:
        while rclpy.ok() and not node.stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.failed:
            raise RuntimeError(str(node.failed))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        for worker in node.workers:
            worker.join()
        timer.cancel()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("synthetic", "physical"), default="synthetic")
    parser.add_argument("--profile", choices=WORKLOADS, default="all")
    parser.add_argument("--configurations", default="A,B,C,D")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--seconds", type=float, default=8)
    parser.add_argument("--warmup", type=float, default=5)
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--output", type=Path, default=Path("/tmp/remibot_perception_benchmark"))
    parser.add_argument("--without-ir", action="store_true", help="Disable IR acquisition and omit both IR subscriptions")
    parser.add_argument("--without-cloud", action="store_true", help="Disable cloud generation and subscription")
    parser.add_argument("--subscribe", action="append", default=[], help="Additional camera/stream, repeatable")
    parser.add_argument("--extra", action="append", default=[], help="Additional launch key:=value, repeatable")
    parser.add_argument("--reference", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.reference:
        synthetic_reference(args)
        return
    selected = args.configurations.split(",")
    if not os.environ.get("ROS_DOMAIN_ID") or int(os.environ["ROS_DOMAIN_ID"]) == 0:
        parser.error("Set an unused nonzero ROS_DOMAIN_ID for the benchmark")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("Set ROS_LOCALHOST_ONLY=1 in the parent environment")
    if set(selected)-set("ABCD") or args.fps < 1 or args.seconds <= 0 or args.warmup < 1:
        parser.error("Select A,B,C,D and positive rates and run lengths")
    if "A" in selected and (args.profile in ("compressed", "demand") or
                            (args.source == "physical" and args.profile != "all")):
        parser.error("A supports synthetic profiles except compressed/demand, and physical profile all")
    args.output.mkdir(parents=True, exist_ok=True)
    results = [run_one(args, config, args.output) for config in selected]
    summary = [{
        "configuration": r["configuration"], "source": r["source"], "profile": r["profile"], "stream": name,
        **values, "launched_tree_cpu_pct_one_core": r["launched_process_tree"]["cpu_percent_one_core"],
        "launched_tree_end_rss_mib": r["launched_process_tree"]["end_rss_mib"],
        "external_probe_cpu_pct_one_core": r["launched_process_tree"]["external_probe_cpu_percent_one_core"],
        "cpu_pct_one_core_sum_medians": r["sum_camera_process_median_cpu_percent_one_core"],
        "rss_mib_sum_process_peaks": r["sum_camera_process_peak_rss_mib"], "sync_pairs": r["sync"]["pairs"],
        "sync_abs_p95_ms": r["sync"]["absolute_p95_ms"],
    } for r in results for name, values in r["subscriber"].items()]
    with (args.output/f"{args.source}_{args.profile}.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)


if __name__ == "__main__":
    main()

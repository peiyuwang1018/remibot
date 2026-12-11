"""Bound the queues between camera acquisition, CPU filtering, and the renderer."""

from collections import deque
from dataclasses import dataclass, replace
from queue import Empty, Full, Queue
from threading import Event, Lock, Thread
from time import perf_counter

import numpy as np

from .camera import RealSenseCamera, RgbdFrame, StreamConfig
from .cloud_filters import FilterSettings, filter_cloud
from .pointcloud import CloudProjector, PointCloud, ProjectedCloud


@dataclass(frozen=True)
class CloudResult:
    frame: RgbdFrame
    raw: ProjectedCloud
    filtered: PointCloud
    settings: FilterSettings
    processing_ms: float
    capture_to_cloud_ms: float
    stage_ms: dict[str, float]


def _put_latest(queue, item):
    try:
        queue.put_nowait(item)
    except Full:
        try:
            queue.get_nowait()
        except Empty:
            pass
        queue.put_nowait(item)


class CloudPipeline:
    def __init__(self, config: StreamConfig, settings: FilterSettings):
        self.config = replace(config, retain_aligned_depth=True)
        self.settings = settings
        self.capture_config = self.config
        self.emitter_settings = None
        self._stop = Event()
        self._frames = Queue(maxsize=1)
        self._results = Queue(maxsize=1)
        self._lock = Lock()
        self._threads = [Thread(target=self._guard, args=(task,), name=name)
                         for name, task in (("camera", self._acquire), ("cloud", self._process))]
        self._error = None
        self._camera_count = self._cloud_count = 0
        self._timings = deque(maxlen=4096)
        self._first_capture = None
        self._last_capture = None
        self._max_capture_gap = 0.0

    def __enter__(self):
        for thread in self._threads:
            thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        for thread in self._threads:
            thread.join()

    def _guard(self, task):
        try:
            task()
        except Exception as exc:
            with self._lock:
                self._error = exc
            self._stop.set()

    def check(self):
        with self._lock:
            error = self._error
        if error is not None:
            raise RuntimeError(f"Point cloud pipeline failed: {error}") from error

    def counts(self):
        with self._lock:
            return self._camera_count, self._cloud_count

    def summary(self):
        with self._lock:
            camera, clouds = self._camera_count, self._cloud_count
            duration = (self._last_capture - self._first_capture) if camera > 1 else 0
            gap = self._max_capture_gap
            times = np.asarray(list(self._timings))
        return {"camera_frames": camera, "cloud_frames": clouds,
                "camera_fps": (camera - 1) / duration if duration else 0,
                "max_camera_gap_s": gap,
                "processing_median_ms": float(np.median(times)) if times.size else 0,
                "processing_p95_ms": float(np.percentile(times, 95)) if times.size else 0}

    def latest(self, timeout=0):
        self.check()
        try:
            return self._results.get(timeout=timeout)
        except Empty:
            self.check()
            return None

    def _acquire(self):
        with RealSenseCamera(self.config) as camera:
            self.capture_config = replace(self.config, serial=camera.device_serial)
            try:
                self.emitter_settings = camera.emitter.read()
            except RuntimeError:
                self.emitter_settings = None
            last_ids = None
            while not self._stop.is_set():
                frame = camera.read(timeout_ms=2000)
                now = perf_counter()
                ids = (frame.rgb_frame_number, frame.depth_frame_number)
                if ids == last_ids:
                    continue
                if last_ids is not None and any(new < old for new, old in zip(ids, last_ids)):
                    raise RuntimeError("Camera frame counter regressed")
                last_ids = ids
                with self._lock:
                    self._camera_count += 1
                    if self._first_capture is None:
                        self._first_capture = now
                    if self._last_capture is not None:
                        self._max_capture_gap = max(self._max_capture_gap, now - self._last_capture)
                    self._last_capture = now
                _put_latest(self._frames, (frame, now))

    def _process(self):
        projector = CloudProjector()
        while not self._stop.is_set():
            try:
                frame, capture_time = self._frames.get(timeout=0.1)
            except Empty:
                continue
            start = perf_counter()
            raw = projector.project(frame)
            projection_ms = (perf_counter() - start) * 1000
            settings = self.settings
            filtered, timings = filter_cloud(raw, settings)
            stop = perf_counter()
            frame = replace(frame, sdk_aligned_depth=None)
            result = CloudResult(frame, raw, filtered, settings, (stop - start) * 1000,
                                 (stop - capture_time) * 1000, {"projection": projection_ms, **timings})
            with self._lock:
                self._cloud_count += 1
                self._timings.append(result.processing_ms)
            _put_latest(self._results, result)

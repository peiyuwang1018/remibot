"""Clock conversion and bounded nearest-neighbor pairing."""

from collections import deque
from dataclasses import dataclass
import time

from rclpy.time import Time


@dataclass(frozen=True)
class SampleTime:
    raw_ns: int
    domain: str
    frame_number: int
    stamp_ns: int
    capture_steady_ns: int
    conversion: str

    def msg(self):
        return Time(nanoseconds=self.stamp_ns).to_msg()


class DeviceClock:
    def __init__(self):
        self.offsets = deque(maxlen=150)
        self.last = None
        self.last_ros = None

    def convert(self, raw_ns, domain, sequence, ros_now, steady_now, wall_now):
        if domain == "v4l2_monotonic":
            captured, conversion = raw_ns, "host_monotonic"
        elif domain in ("global_time", "system_time") and abs(wall_now - raw_ns) < 60_000_000_000:
            captured, conversion = steady_now + raw_ns - wall_now, "unix_host_anchor"
        elif domain == "hardware_clock" and raw_ns >= 0:
            previous = self.last
            if previous is not None and (raw_ns < previous[0] or
                    abs((raw_ns - previous[0]) - (steady_now - previous[1])) > 2_000_000_000):
                self.offsets.clear()
            self.last = raw_ns, steady_now
            self.offsets.append(steady_now - raw_ns)
            captured, conversion = raw_ns + min(self.offsets), "hardware_recent_minimum_arrival_offset"
        else:
            captured, conversion = steady_now, "arrival"
        captured = min(captured, steady_now)
        stamp = ros_now - (steady_now - captured)
        if stamp <= 0 or (self.last_ros is not None and stamp <= self.last_ros):
            return None
        self.last_ros = stamp
        return SampleTime(raw_ns, domain, sequence, stamp, captured, conversion)


def anchors(node, arrival_steady=None, arrival_wall=None):
    if node.get_clock().ros_time_is_active:
        raise RuntimeError("Physical sensors require system ROS time")
    now = node.get_clock().now().nanoseconds
    steady = time.monotonic_ns()
    wall = time.time_ns()
    if arrival_steady is not None:
        now -= steady - arrival_steady
        steady, wall = arrival_steady, arrival_wall
    return now, steady, wall


class ApproximatePairs:
    """Match published RGB headers once within the tolerance, without copying images."""

    def __init__(self, slop_ms, capacity=8):
        if not 0 < slop_ms <= 500:
            raise ValueError("sync_slop_ms must be in (0, 500]")
        self.slop = round(slop_ms * 1_000_000)
        self.queues = [deque(maxlen=capacity), deque(maxlen=capacity)]
        self.unpaired = [0, 0]

    def push(self, source, stamp):
        mine, other = self.queues[source], self.queues[1-source]
        while other and other[0] < stamp - self.slop:
            other.popleft()
            self.unpaired[1-source] += 1
        if other:
            match = min(other, key=lambda value: abs(value - stamp))
            if abs(match - stamp) <= self.slop:
                other.remove(match)
                return (stamp, match) if source == 0 else (match, stamp)
        if len(mine) == mine.maxlen:
            self.unpaired[source] += 1
        mine.append(stamp)
        return None


class PublicationRate:
    def __init__(self, period_ns):
        self.period = period_ns
        self.deadline = None

    def ready(self, stamp_ns):
        if not self.period or (self.deadline is not None and stamp_ns < self.deadline):
            return False
        deadline = stamp_ns if self.deadline is None else self.deadline
        self.deadline = deadline + ((stamp_ns - deadline) // self.period + 1) * self.period
        return True


def sim_stamp(stamp, sequence):
    return SampleTime(stamp, "simulation", sequence, stamp, time.monotonic_ns(), "simulation_clock")

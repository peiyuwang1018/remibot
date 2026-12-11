"""Small Linux V4L2 capture adapter exposing kernel buffer statistics."""

import ctypes as c
from dataclasses import dataclass
import errno
from fractions import Fraction
import fcntl
from itertools import count
import mmap
import os
from pathlib import Path
import select
import stat
import time


U32 = c.c_uint32
CAPTURE, MMAP = 1, 1
MONOTONIC, TIMESTAMP_MASK, BUFFER_ERROR = 0x2000, 0xE000, 0x40
CONTROL_UNAVAILABLE = 0x02 | 0x04 | 0x10  # grabbed, read-only, inactive
MANUAL_CONTROLS = {"auto_exposure": (1, "exposure_time_absolute"),
                   "white_balance_automatic": (0, "white_balance_temperature")}
USB_ID = ("0c45", "6368")
CONTROLS = {
    "brightness": 0x00980900, "contrast": 0x00980901, "saturation": 0x00980902,
    "white_balance_automatic": 0x0098090C, "gamma": 0x00980910,
    "power_line_frequency": 0x00980918, "white_balance_temperature": 0x0098091A,
    "sharpness": 0x0098091B, "backlight_compensation": 0x0098091C,
    "auto_exposure": 0x009A0901,
    "exposure_time_absolute": 0x009A0902, "exposure_dynamic_framerate": 0x009A0903,
    "focus_absolute": 0x009A090A, "focus_automatic_continuous": 0x009A090C,
}


class Capability(c.Structure):
    _fields_ = [("driver", c.c_char * 16), ("card", c.c_char * 32), ("bus", c.c_char * 32),
                ("version", U32), ("capabilities", U32), ("device_caps", U32), ("reserved", U32 * 3)]


class PixelFormat(c.Structure):
    _fields_ = [(name, U32) for name in (
        "width", "height", "fourcc", "field", "stride", "size", "colorspace", "priv",
        "flags", "ycbcr", "quantization", "transfer",
    )]


class FormatData(c.Union):
    _fields_ = [("pix", PixelFormat), ("padding", c.c_byte * 200), ("alignment", c.c_void_p)]


class Format(c.Structure):
    _fields_ = [("type", U32), ("data", FormatData)]


class CaptureParameters(c.Structure):
    _fields_ = [("capability", U32), ("mode", U32), ("numerator", U32), ("denominator", U32),
                ("extended", U32), ("readbuffers", U32), ("reserved", U32 * 4)]


class ParameterData(c.Union):
    _fields_ = [("capture", CaptureParameters), ("padding", c.c_byte * 200)]


class Parameters(c.Structure):
    _fields_ = [("type", U32), ("data", ParameterData)]


class RequestBuffers(c.Structure):
    _fields_ = [("count", U32), ("type", U32), ("memory", U32), ("capabilities", U32),
                ("flags", c.c_uint8), ("reserved", c.c_uint8 * 3)]


class Timeval(c.Structure):
    _fields_ = [("seconds", c.c_long), ("microseconds", c.c_long)]


class Timecode(c.Structure):
    _fields_ = [("type", U32), ("flags", U32), ("parts", c.c_uint8 * 8)]


class BufferMemory(c.Union):
    _fields_ = [("offset", U32), ("userptr", c.c_ulong), ("planes", c.c_void_p), ("fd", c.c_int32)]


class Buffer(c.Structure):
    _fields_ = [("index", U32), ("type", U32), ("bytesused", U32), ("flags", U32), ("field", U32),
                ("timestamp", Timeval), ("timecode", Timecode), ("sequence", U32), ("memory", U32),
                ("location", BufferMemory), ("length", U32), ("reserved2", U32), ("request_fd", c.c_int32)]


class QueryControl(c.Structure):
    _fields_ = [("id", U32), ("type", U32), ("name", c.c_char * 32),
                ("minimum", c.c_int32), ("maximum", c.c_int32), ("step", c.c_int32),
                ("default", c.c_int32), ("flags", U32), ("reserved", U32 * 2)]


class Control(c.Structure):
    _fields_ = [("id", U32), ("value", c.c_int32)]


class QueryMenu(c.Structure):
    _pack_ = 1
    _fields_ = [("id", U32), ("index", U32), ("data", c.c_char * 32), ("reserved", U32)]


class FormatDescription(c.Structure):
    _fields_ = [("index", U32), ("type", U32), ("flags", U32), ("description", c.c_char * 32),
                ("fourcc", U32), ("reserved", U32 * 4)]


class FrameSize(c.Structure):
    _fields_ = [("index", U32), ("fourcc", U32), ("type", U32),
                ("data", U32 * 6), ("reserved", U32 * 2)]


class FrameInterval(c.Structure):
    _fields_ = [("index", U32), ("fourcc", U32), ("width", U32), ("height", U32), ("type", U32),
                ("data", U32 * 6), ("reserved", U32 * 2)]


def _ioctl(fd, number, value, direction=3):
    # Linux generic ioctl encoding, used by the x86-64 Docker and Ubuntu hosts.
    request = (direction << 30) | (c.sizeof(value) << 16) | (ord("V") << 8) | number
    fcntl.ioctl(fd, request, value, True)
    return value


def _is_microdia(path):
    try:
        info = path.stat()
        if not stat.S_ISCHR(info.st_mode):
            return False
        endpoint = Path(f"/sys/dev/char/{os.major(info.st_rdev)}:{os.minor(info.st_rdev)}").resolve(strict=True)
        if (endpoint / "index").read_text().strip() != "0":
            return False
        for parent in endpoint.parents:
            if (parent / "idVendor").is_file() and (parent / "idProduct").is_file():
                return ((parent / "idVendor").read_text().strip(), (parent / "idProduct").read_text().strip()) == USB_ID
    except OSError:
        return False
    return False


def find_device(device=None):
    if device is not None:
        path = Path(device)
        if not _is_microdia(path):
            raise ValueError(f"{path} is not the Microdia 0c45:6368 primary capture node")
        return path
    alias = Path("/dev/gripper-rgb")
    if _is_microdia(alias):
        return alias
    paths = [path for path in sorted(Path("/dev/v4l/by-path").glob("*-video-index0")) if _is_microdia(path)]
    if not paths:
        paths = [path for path in sorted(Path("/dev/v4l/by-id").glob("*-video-index0")) if _is_microdia(path)]
    distinct = {path.resolve(): path for path in paths}
    if len(distinct) != 1:
        raise ValueError("Expected one Microdia stable capture path; pass --device to select it")
    return next(iter(distinct.values()))


def _fourcc(name):
    return int.from_bytes(name.encode("ascii"), "little")


def _enumerate(fd, request, entry, *args):
    for index in count():
        try:
            yield _ioctl(fd, request, entry(index, *args))
        except OSError as exc:
            if exc.errno == errno.EINVAL:
                return
            raise


@dataclass(frozen=True)
class Profile:
    width: int
    height: int
    fourcc: str
    fps: float


def _read_profile(pixels, interval):
    fps = interval.denominator / interval.numerator if interval.numerator else None
    fourcc = pixels.fourcc.to_bytes(4, "little").decode("ascii", errors="replace")
    return Profile(pixels.width, pixels.height, fourcc, fps)


@dataclass(frozen=True)
class Frame:
    payload: bytes
    sequence: int
    driver_seconds: float
    host_seconds: float
    flags: int


class Camera:
    def __init__(self, path):
        self.path = path
        self.fd = None
        self._original = {}
        self._maps = []
        self._streaming = False
        self._buffers = False
        self._format = self._parameters = None
        self.profile = None
        self.stride = 0

    def __enter__(self):
        self.fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK)
        try:
            cap = _ioctl(self.fd, 0, Capability(), 2)
            if cap.device_caps & 0x04000001 != 0x04000001:
                raise RuntimeError("Node does not support streaming video capture")
            return self
        except BaseException:
            os.close(self.fd)
            self.fd = None
            raise

    def __exit__(self, *_):
        errors = self._stop()
        # Enter manual modes before restoring their dependent cached values.
        for mode, (value, dependent) in MANUAL_CONTROLS.items():
            if mode in self._original and dependent in self._original:
                try:
                    self._set(mode, value)
                except OSError as exc:
                    errors.append(f"prepare restore {mode}: {exc}")
        # Restore modes last so the driver still accepts manual values.
        original = sorted(reversed(tuple(self._original.items())), key=lambda entry: entry[0] in MANUAL_CONTROLS)
        for name, value in original:
            try:
                self._set(name, value)
                if self.get_control(name) != value:
                    errors.append(f"{name} restored to a different value")
            except OSError as exc:
                errors.append(f"restore {name}: {exc}")
        try:
            if self._format is not None:
                _ioctl(self.fd, 5, self._format)
            if self._parameters is not None:
                _ioctl(self.fd, 22, self._parameters)
        except OSError as exc:
            errors.append(f"restore capture profile: {exc}")
        finally:
            os.close(self.fd)
            self.fd = None
            self._streaming = False
            self._maps.clear()
            self._original.clear()
            self._format = self._parameters = None
        if errors:
            raise RuntimeError("; ".join(errors))

    def _stop(self):
        errors = []
        if self._streaming:
            try:
                _ioctl(self.fd, 19, c.c_int(CAPTURE), 1)
            except OSError as exc:
                errors.append(f"STREAMOFF: {exc}")
        self._streaming = False
        for mapping in self._maps:
            mapping.close()
        self._maps.clear()
        if self._buffers:
            try:
                _ioctl(self.fd, 8, RequestBuffers(0, CAPTURE, MMAP))
                self._buffers = False
            except OSError as exc:
                errors.append(f"release capture buffers: {exc}")
        return errors

    def reconfigure(self, requested):
        previous = self.profile
        errors = self._stop()
        if errors:
            raise RuntimeError("; ".join(errors))
        try:
            return self.start(requested)
        except (OSError, RuntimeError) as exc:
            errors = self._stop()
            if errors:
                raise RuntimeError(f"{exc}; {'; '.join(errors)}") from exc
            if previous is not None and previous.fps:
                try:
                    self.start(previous)
                except (OSError, RuntimeError) as rollback:
                    self._stop()
                    raise RuntimeError(f"{exc}; stream recovery failed: {rollback}") from exc
            raise

    def profiles(self):
        """Enumerate the discrete profiles advertised by the UVC camera."""
        for fmt in _enumerate(self.fd, 2, FormatDescription, CAPTURE):
            name = fmt.fourcc.to_bytes(4, "little").decode("ascii", errors="replace")
            if name not in ("MJPG", "YUYV"):
                continue
            for size in _enumerate(self.fd, 74, FrameSize, fmt.fourcc):
                if size.type != 1:
                    break
                width, height = size.data[:2]
                for interval in _enumerate(self.fd, 75, FrameInterval, fmt.fourcc, width, height):
                    if interval.type != 1:
                        break
                    numerator, denominator = interval.data[:2]
                    if numerator and denominator:
                        yield Profile(width, height, name, denominator / numerator)

    def get_control(self, name):
        return _ioctl(self.fd, 27, Control(CONTROLS[name])).value

    def controls(self, detailed=False):
        result = {}
        for name, control in CONTROLS.items():
            try:
                info = _ioctl(self.fd, 36, QueryControl(control))
                if not info.flags & (1 | 0x40):
                    result[name] = {key: getattr(info, key) for key in ("minimum", "maximum", "step", "default", "flags")}
                    result[name]["value"] = self.get_control(name)
                    if detailed and info.type in (3, 9):
                        menu = {}
                        for index in range(info.minimum, info.maximum + 1):
                            try:
                                entry = _ioctl(self.fd, 37, QueryMenu(control, index))
                            except OSError as exc:
                                if exc.errno != errno.EINVAL:
                                    raise
                                continue
                            if info.type == 3:
                                menu[index] = entry.data.decode(errors="replace")
                            else:
                                menu[index] = str(c.c_int64.from_buffer_copy(bytes(entry)[8:16]).value)
                        result[name]["menu"] = menu
            except OSError as exc:
                if exc.errno != errno.EINVAL:
                    raise
        return result

    def _set(self, name, value):
        _ioctl(self.fd, 28, Control(CONTROLS[name], value))

    def set_control(self, name, value):
        before = self.get_control(name)
        if before != value:
            self._original.setdefault(name, before)
            if name in MANUAL_CONTROLS:
                _, dependent = MANUAL_CONTROLS[name]
                if dependent not in self._original:
                    try:
                        self._original[dependent] = self.get_control(dependent)
                    except OSError as exc:
                        if exc.errno != errno.EINVAL:
                            raise
            self._set(name, value)
        return self.get_control(name)

    def start(self, requested: Profile):
        if self._streaming:
            raise RuntimeError("The camera is already streaming")
        if self._format is None:
            self._format = _ioctl(self.fd, 4, Format(CAPTURE))
            self._parameters = _ioctl(self.fd, 21, Parameters(CAPTURE))
        fmt = Format(CAPTURE)
        fmt.data.pix.width = requested.width
        fmt.data.pix.height = requested.height
        fmt.data.pix.fourcc = _fourcc(requested.fourcc)
        actual = _ioctl(self.fd, 5, fmt).data.pix
        rate = 1 / Fraction(str(requested.fps)).limit_denominator(10000)
        params = Parameters(CAPTURE)
        params.data.capture.numerator, params.data.capture.denominator = rate.numerator, rate.denominator
        actual_rate = _ioctl(self.fd, 22, params).data.capture
        self.profile = _read_profile(actual, actual_rate)
        self.stride = actual.stride
        request = _ioctl(self.fd, 8, RequestBuffers(6, CAPTURE, MMAP))
        self._buffers = request.count > 0
        if request.count < 2:
            raise RuntimeError("The camera allocated fewer than two capture buffers")
        for index in range(request.count):
            buf = Buffer(index=index, type=CAPTURE, memory=MMAP)
            _ioctl(self.fd, 9, buf)
            self._maps.append(mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE,
                                        offset=buf.location.offset))
            _ioctl(self.fd, 15, buf)
        _ioctl(self.fd, 18, c.c_int(CAPTURE), 1)
        self._streaming = True
        self._poller = select.poll()
        self._poller.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP)
        return self.profile

    def read_profile(self):
        pixels = _ioctl(self.fd, 4, Format(CAPTURE)).data.pix
        interval = _ioctl(self.fd, 21, Parameters(CAPTURE)).data.capture
        return _read_profile(pixels, interval)

    def read(self, timeout_ms=1000):
        events = self._poller.poll(timeout_ms)
        if not events:
            return None
        flags = events[0][1]
        if not flags & select.POLLIN:
            raise OSError(f"Video device poll failed (0x{flags:x})")
        buf = Buffer(type=CAPTURE, memory=MMAP)
        try:
            _ioctl(self.fd, 17, buf)
        except BlockingIOError:
            return None
        host_time = time.monotonic()
        try:
            return Frame(self._maps[buf.index][:buf.bytesused], buf.sequence,
                         buf.timestamp.seconds + buf.timestamp.microseconds / 1e6,
                         host_time, buf.flags)
        finally:
            _ioctl(self.fd, 15, buf)

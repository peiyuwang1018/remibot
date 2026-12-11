# RealSense D435i in the Remibot Docker environment

The image builds librealsense **v2.59.2** and its Python 3.10 bindings with the
RSUSB backend. RSUSB handles camera video and HID interfaces in userspace through
`/dev/bus/usb`. The image removes the PyPI `pyrealsense2` wheel if it is present
in the base image. Ubuntu supplies the libusb runtime inside the container.

The Compose service runs the Humble shell with the workspace at
`/root/kitchen_arm_ws`. It reuses `remibot_build`, `remibot_install`, `remibot_log`,
the `remibot_network` bridge, the X11 socket and software-rendering settings, and
the existing 512 MiB shared-memory allocation. Compose starts a shell. The arm
launch scripts remain separate from the camera smoke test. The image includes
`libxkbfile1` for the console's QtWebEngine runtime.

## Configure the camera bus

Connect the D435i to a USB 3 port and run these commands on the Docker host.
`lsusb -t` should show the camera at `5000M` or faster.

```bash
lsusb -d 8086:0b3a
lsusb -t
```

Set `REALSENSE_USB_BUS` to the three digits after `Bus` in the output, including
leading zeros. Add the setting to the repository-root `.env` to reuse it across
Compose commands. For the lab host, the detected bus was `006`.

```dotenv
REALSENSE_USB_BUS=006
```

The container gets a read-only bind mount of that bus directory and read/write
access to USB character devices (major 189). Devices on the selected bus are
visible to the container. Docker's default isolation stays enabled. Same-bus
reconnects expose the newly numbered USB node through the existing bind mount.
Restart the camera application after reconnecting. If the camera moves to a
different bus, update `.env` and run `docker compose up -d --force-recreate`.

## Migrate the existing Remibot container

Run the Docker commands as a user authorized to access the host Docker daemon.
Keep the original container and named volumes during migration. The lab container
stores `/root/motor_test_ws`, `candletool`, MoveIt, and operator settings in its
container filesystem. The workspace bind mount and named volumes persist
separately. Check the mounts and local changes, then take a local image snapshot
while the container is idle.

```bash
docker inspect --format '{{json .Mounts}}' remibot
docker diff remibot
docker commit remibot remibot-preserved:64d7a120b758
```

If the snapshot already exists from migration, use it for this step. Add the
following to `.env` so subsequent builds use the preserved arm environment.

```dotenv
REMIBOT_BASE_IMAGE=remibot-preserved:64d7a120b758
```

If running Compose from a separate `feat/camera` worktree, also set
`REMIBOT_WORKSPACE` in that worktree's `.env` to the absolute path of the
original host workspace. This keeps the arm workspace mount and its data
at the same location inside the replacement container.

Build and start a candidate while keeping the original container available.
Run the camera tests below against the candidate before switching names.

```bash
docker compose build
REMIBOT_CONTAINER_NAME=remibot-camera-candidate docker compose up -d --no-build
```

After verifying capture and the preserved workspace, switch the Compose service
into the original name. Compose recreates the candidate with the same image and
external volumes.

```bash
docker rename remibot remibot-before-realsense
docker compose up -d --no-build --force-recreate
```

The old container remains available as `remibot-before-realsense`. To return to
it, run `docker compose down`, rename `remibot-before-realsense` back to
`remibot`, and run `docker start remibot` if needed. Keep the preserved image
local because it includes the old container's files and settings.

For a fresh camera-only Humble setup, omit `REMIBOT_BASE_IMAGE` and create the
external network and volumes once if they do not already exist. The fresh image
uses the standard Humble desktop base. The lab's separate motor workspace and
locally installed arm dependencies come from the preserved image during
migration.

```bash
docker network create remibot_network
docker volume create remibot_build
docker volume create remibot_install
docker volume create remibot_log
docker compose up -d --build
```

For GPU passthrough on a host with NVIDIA Container Toolkit configured for
Docker, use Compose 2.30 or later and include the GPU override when starting or
recreating the service.

```bash
docker compose -f compose.yaml -f compose.gpu.yaml up -d
docker compose exec -T remibot nvidia-smi
```

## Test camera access

```bash
docker compose exec -T remibot lsusb -d 8086:0b3a
docker compose exec -T remibot /usr/bin/python3 -c \
  'import pyrealsense2 as rs; print(len(rs.context().query_devices()))'
docker compose exec -T remibot /usr/bin/python3 -u - < scripts/realsense_smoke_test.py
```

The smoke test prints the camera name, serial number, and firmware. It captures
640x480 RGB8 and Z16 frames at 30 fps, prints both sets of intrinsics, and reports
the first valid depth sample near the image center when one is available. If
there is more than one D435i, pass `--serial CAMERA_SERIAL` after the Python `-`. The test exits
nonzero on camera discovery, stream, or frame errors and stops the pipeline after
capture. Close other camera applications before running it.

### Troubleshoot host USB errors

If `lsusb -d 8086:0b3a` produces no output on the host or the kernel reports USB
protocol errors (`-71`), unplug the camera and reconnect it directly to a USB 3
port. Verify `lsusb -d 8086:0b3a` and `lsusb -t` on the host again before retrying
the container test. If the bus number changed, update `REALSENSE_USB_BUS` and
recreate the Compose service using the same container name.

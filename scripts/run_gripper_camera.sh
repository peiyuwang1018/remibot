#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export REMIBOT_WORKSPACE="$PWD"

device="$(/usr/bin/python3 - "${GRIPPER_VIDEO_DEVICE:-}" <<'PY'
import sys
from gripper_camera.v4l2 import find_device

try:
    print(find_device(sys.argv[1] or None).resolve())
except ValueError as exc:
    sys.exit(str(exc))
PY
)"
export GRIPPER_VIDEO_DEVICE="$device"

# Use the live D435i bus when possible. Compose can also read it from .env.
if [[ -z "${REALSENSE_USB_BUS:-}" ]] && command -v lsusb >/dev/null; then
    bus="$(lsusb -d 8086:0b3a | awk 'NR == 1 {print $2} END {if (NR != 1) exit 1}')" || bus=""
    if [[ -n "$bus" ]]; then
        export REALSENSE_USB_BUS="$bus"
    fi
fi
exec docker compose -p remibot-gripper-optics -f compose.yaml -f compose.gripper.yaml \
    run --rm --no-deps --pull never -w /root/kitchen_arm_ws remibot \
    /usr/bin/python3 -m gripper_camera run --output data/gripper_optics "$@"

# December 2026 camera evaluation data

The [English report](../../docs/dual_camera_evaluation_report.md) and [Chinese report](../../docs/dual_camera_evaluation_report_CN.md) use the CSV tables and `results.json` in this directory. The inventory includes per-session conditions, sample counts, input filenames, SHA-256 hashes and flags for exclusions and missing information. UTC session names are preserved. Blank CSV cells indicate unavailable or inapplicable quantities. Text columns containing arrays or objects use JSON.

| Outputs | Contents |
|---|---|
| `inventory.csv`, `snapshots.csv` | 91 source records, including six RGB-D/cloud snapshots, original benchmark and probe logs, mount evaluation and filtered host journal |
| `depth.csv`, `paired_filters.csv` | 85 variant-run rows, 68 same-run paired comparisons, original entered references, validity, per-run timing and error |
| `plane.csv`, `spatial_replay.csv` | 70 verified plane fits and 14 full-frame spatial replays |
| `dimensions.csv`, `dimension_endpoints.csv` | Four picked lengths and eight endpoint checks |
| `focus.csv`, `focus_windows.csv` | 14 captures and 429 individual sharpness scores |
| `calibration_views.csv`, `calibration_errors.csv`, `calibration_per_image.csv` | 64 verified images, regional corner counts, validation splits and per-image scores |
| `timing.csv` | Original standalone and ROS 2 rates with layer-specific units |
| `results.json` | All tables plus fit matrices, distortion, pose groups, coverage grids and software versions |

## Evidence copies and original locations

- The original depth, RGB-D and cloud folders were under `<main-workspace>/data`, mounted on the existing Remibot containers at `/root/kitchen_arm_ws/data`.
- Focus and calibration files were captured in `data/gripper_optics` in the camera checkout. Some original directories and manifests are root-readable only. The analysis used a read-only mount to extract a temporary copy. It did not modify permissions on original records.
- Four earlier snapshots were recovered from `remibot-camera-candidate:/tmp/remibot-cloud-validation`, `/tmp/remibot-cloud-controls-hxa6h7mm`, `/tmp/remibot-cloud-controls-lmc1y1n8` and `/tmp/remibot-stereo-check-dnwept5h`. The two included simulation launch logs came from the same container’s `/tmp/ros6-stage`.
- The original benchmark JSONs are from `remibot-gripper-candidate:/tmp/gripper-results` and its host copy at `/tmp/remibot-gripper-report.LM7WQB/gripper-results`. The three ROS probes and mount scores were copied from `/tmp/remibot-ros6/validation` on the host. The physical IR probe matched the host’s `physical-ir-initial.json` byte for byte, and the simulation probe matched `remibot-camera-candidate:/tmp/ros6-stage/sim.json`.
- The separate viewer records came from `/tmp/remibot6-eye.9x1v47`. The USB excerpt retains selected UVC, USB enumeration, errors and disconnect lines from the host kernel journal for the two campaign days, formatted in UTC. The excerpt is not a continuous bus trace.
- No physical FOV session, calibrated camera-to-robot mounts, final grasp-grade dataset or full per-frame benchmark timestamps were located. Additional depth reference positions at 500 and 600 mm were listed in the protocol, but no sessions at those distances were found. The two suspect depth references, the empty run and the three suspect dimension pairs are retained in the inventory.

## Regenerate offline

Use a normal Python environment with NumPy, OpenCV and Matplotlib, or the already installed lab image. To reproduce the historical numerical fit and exactly redetect the saved corner coordinates, use OpenCV **4.11.0**. The report figures and tables were generated in the lab image. A run with OpenCV 4.6.0 can use fallback detection/refinement for verification and produces a slightly different pinhole fit. The script always fits the original saved corner coordinates and logs detector discrepancies separately.

Stage inputs in the following layout. The four Docker scratch snapshot folders are included when present.

```text
/your/readable/staging/
  cloud_experiments/
  depth_experiments/
  gripper_optics/
  rgbd_experiments/
  docker-scratch/
    remibot-cloud-controls-hxa6h7mm/
    remibot-cloud-controls-lmc1y1n8/
    remibot-cloud-validation/
    remibot-stereo-check-dnwept5h/
```

If the originals are readable, copy them directly to staging. The following commands show how the protected records can be staged from the lab Docker installation. Run these from the camera workspace. They mount or archive inputs read-only and use temporary directories.

```bash
set -euo pipefail
stage=$(mktemp -d)
generated=$(mktemp -d)
mkdir -p "$stage/gripper_optics" "$stage/docker-scratch" "$generated/summary" "$generated/figures"
lab_image=$(docker inspect --format '{{.Image}}' remibot-gripper-candidate)

docker exec remibot tar -C /root/kitchen_arm_ws/data -cf - \
  depth_experiments cloud_experiments rgbd_experiments | tar -C "$stage" -xf -

docker run --rm --pull=never --network none --read-only \
  --mount "type=bind,src=$PWD/data/gripper_optics,dst=/records,readonly" \
  --entrypoint tar "$lab_image" -C /records -cf - . | tar -C "$stage/gripper_optics" -xf -

docker exec remibot-camera-candidate tar -C /tmp -cf - \
  remibot-cloud-validation remibot-cloud-controls-hxa6h7mm \
  remibot-cloud-controls-lmc1y1n8 remibot-stereo-check-dnwept5h | tar -C "$stage/docker-scratch" -xf -

docker run --rm --pull=never --network none --read-only --tmpfs /tmp:rw,noexec,nosuid \
  --user "$(id -u):$(id -g)" -e MPLCONFIGDIR=/tmp/matplotlib -e OPENBLAS_NUM_THREADS=1 \
  --mount "type=bind,src=$PWD,dst=/repo,readonly" \
  --mount "type=bind,src=$stage,dst=/records,readonly" \
  --mount "type=bind,src=$generated,dst=/generated" \
  --entrypoint /usr/bin/python3 "$lab_image" -B /repo/scripts/analyze_camera_evaluation.py \
  --data-root /records --evidence /repo/data/camera_evaluation_summary/evidence \
  --output /generated/summary --figures /generated/figures
```

For a host run from the camera checkout with the same staged input:

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 python3 scripts/analyze_camera_evaluation.py \
  --data-root "$stage" --output "$generated/summary" --figures "$generated/figures"
```

The analysis is offline. It recomputes metrics from arrays, PLY, frame tables and image records. It uses benchmark JSON summaries where the acquisition tool retained only aggregates. It never writes to the original experiment roots.

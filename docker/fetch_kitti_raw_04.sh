#!/usr/bin/env bash
# Download the KITTI raw drive that corresponds to KITTI Odometry sequence 04
# (2011_09_30_drive_0016, 271 scans, ~1.1 GB zip) plus its calibration, and
# unpack them into the layout expected by the kitti_raw dataloader:
#   <dest>/2011_09_30/{calib_*.txt, 2011_09_30_drive_0016_sync/{oxts,velodyne_points}}
# Only the velodyne_points and oxts folders are extracted (camera images are skipped).
#
# Usage: docker/fetch_kitti_raw_04.sh <dest_dir>
# The KITTI dataset is CC BY-NC-SA 3.0 (http://www.cvlibs.net/datasets/kitti/).
set -euo pipefail
DEST="${1:?usage: $0 <dest_dir>}"
BASE="https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"
DRIVE="2011_09_30_drive_0016"
mkdir -p "${DEST}"
cd "${DEST}"
[ -f 2011_09_30_calib.zip ] || curl -fSL -o 2011_09_30_calib.zip "${BASE}/2011_09_30_calib.zip"
[ -f "${DRIVE}_sync.zip" ] || curl -fSL -o "${DRIVE}_sync.zip" "${BASE}/${DRIVE}/${DRIVE}_sync.zip"
unzip -oq 2011_09_30_calib.zip
unzip -oq "${DRIVE}_sync.zip" "2011_09_30/${DRIVE}_sync/velodyne_points/*" "2011_09_30/${DRIVE}_sync/oxts/*"
echo "KITTI raw sequence 04 ready in ${DEST}/2011_09_30"

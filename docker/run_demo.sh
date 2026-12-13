#!/usr/bin/env bash
# KISS-ICP headless demo.
#  1. pytest on the Python package (import of the C++ core through pybind11).
#  2. If KITTI raw data is mounted at ${KISS_ICP_DATA:-/data} (see docker/fetch_kitti_raw_04.sh),
#     run kiss_icp_pipeline on KITTI Odometry sequence 04 (kitti_raw dataloader, deskewing on,
#     default parameters) and evaluate against the OXTS ground truth.
#     Otherwise, run the pipeline on a synthetic scan sequence (docker/synthetic_demo.py).
# Prints "[demo] RESULT: PASS|FAIL".
set -euo pipefail

DATA="${KISS_ICP_DATA:-/data}"
SEQ="${KISS_ICP_SEQUENCE:-04}"
MAX_TRANS_ERR="${KISS_ICP_MAX_TRANS_ERR:-2.0}"   # percent (KITTI relative translational error)
OUT="${KISS_ICP_OUT:-$(mktemp -d)}"
HERE="$(cd "$(dirname "$0")" && pwd)"

echo "[demo] kiss-icp $(kiss_icp_pipeline --version 2>/dev/null | tail -n1)"
echo "[demo] step 1: pytest"
python3 -m pytest -q -p no:cacheprovider "${HERE}/../python/tests"

if [ -d "${DATA}/2011_09_30" ]; then
    echo "[demo] step 2: kiss_icp_pipeline on KITTI raw sequence ${SEQ} from ${DATA}"
    printf 'out_dir: %s\n' "${OUT}" > "${OUT}/config.yaml"
    kiss_icp_pipeline --dataloader kitti_raw --sequence "${SEQ}" \
        --config "${OUT}/config.yaml" "${DATA}"
    LOG="${OUT}/latest/result_metrics.log"
    echo "[demo] ---- ${LOG} ----"
    cat "${LOG}"
    ERR=$(awk -F'|' '/Average Translation Error/ {gsub(/ /,"",$3); print $3}' "${LOG}")
    echo "[demo] Average Translation Error = ${ERR} % (threshold ${MAX_TRANS_ERR} %)"
    if python3 -c "import sys; sys.exit(0 if float('${ERR}') < float('${MAX_TRANS_ERR}') else 1)"; then
        echo "[demo] RESULT: PASS"
    else
        echo "[demo] RESULT: FAIL"
        exit 1
    fi
else
    echo "[demo] no KITTI raw data in ${DATA}; step 2: synthetic sequence"
    python3 "${HERE}/synthetic_demo.py"
fi

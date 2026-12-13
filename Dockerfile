# KISS-ICP (RA-L 2023) - Python package with the C++ core (pybind11), headless demo.
#
# Build:   docker build -t kiss-icp .
#
# Synthetic demo (no download, CPU only):
#          docker run --rm kiss-icp
#
# Paper data: KITTI Odometry sequence 04 from the KITTI raw drive 2011_09_30_drive_0016
# (~1.1 GB download, 271 scans), evaluated against the OXTS ground truth:
#          docker/fetch_kitti_raw_04.sh <data>
#          docker run --rm -v <data>:/data:ro kiss-icp
#
# Other entry points:
#          docker run --rm kiss-icp kiss_icp_pipeline --help
#          docker run --rm -v <data>:/data:ro kiss-icp \
#              kiss_icp_pipeline --dataloader kitti_raw --sequence 04 /data
#          (the pipeline writes results to ./results: run it with -w /tmp, or set
#           out_dir in a --config yaml file)
#
# Environment: KISS_ICP_DATA (default /data), KISS_ICP_SEQUENCE (default 04),
#              KISS_ICP_MAX_TRANS_ERR (% , default 2.0), KISS_ICP_OUT (default: mktemp -d).
# No GPU is used.
FROM python:3.11-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
    && rm -rf /var/lib/apt/lists/*

COPY . /kiss-icp
WORKDIR /kiss-icp

# Python package (builds the C++ core; Eigen, Sophus, TBB and tsl-robin are fetched by CMake).
# python/pyproject.toml sets cmake.minimum-version, which scikit-build-core >= 0.8 rejects
# ("Use cmake.version instead"): build without isolation against scikit-build-core 0.7.x.
RUN python3 -m pip install "scikit-build-core==0.7.1" "pybind11==2.13.6" pyproject-metadata pathspec \
    && python3 -m pip install --verbose --no-build-isolation "./python[test]" PyYAML \
    && kiss_icp_pipeline --version

RUN chmod +x docker/run_demo.sh docker/fetch_kitti_raw_04.sh \
    && useradd -m -u 1000 kiss
USER kiss
WORKDIR /home/kiss

CMD ["/kiss-icp/docker/run_demo.sh"]

#!/usr/bin/env bash
# Build a run's TensorRT FP16 engine, on the Jetson (DAT-03). An engine runs only on the kind of device and the
# TensorRT version it was built with, so it is built on the aircraft's own computer and never committed.
#
#   tools/training/build_engine.sh --run <the run's folder: meta.json and weights/best.onnx> --out <folder for engines>
#
# It asks what the machine is and writes that beside the engine (build_engine.py). Nothing is installed.
set -euo pipefail
if [[ ! -e /etc/nv_tegra_release ]]; then
    echo "build_engine: this is not a Jetson (/etc/nv_tegra_release is not there): the engine is built where it runs" >&2
    exit 2
fi
exec python3 "$(dirname "$0")/build_engine.py" "$@"

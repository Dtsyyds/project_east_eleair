#!/usr/bin/env bash
# Restore this checkout's V4L2 SDK, including the hardware-clock polling guard.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" == --help ]]; then
  echo 'Usage: bash deploy/restore_realsense_sdk.sh'
  echo 'Builds the vendored SDK into .runtime/<platform>/native/install; no system installation.'
  exit 0
fi
source "$ROOT/deploy/env.sh"
BUILD="$TANK_RUNTIME_ROOT/native/librealsense-build"
PREFIX="$TANK_RUNTIME_ROOT/native/install"
cmake -S "$ROOT/third_party/librealsense" -B "$BUILD" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" \
  -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF \
  -DBUILD_TOOLS=OFF -DBUILD_GLSL_EXTENSIONS=OFF -DBUILD_WITH_DDS=OFF \
  -DBUILD_ROSBAG2=OFF -DBUILD_PYTHON_BINDINGS=OFF -DFORCE_RSUSB_BACKEND=OFF
cmake --build "$BUILD" --parallel "${REALSENSE_BUILD_JOBS:-$(nproc)}"
cmake --install "$BUILD"
python3 "$ROOT/tools/system/check_realsense_sdk.py"

#!/bin/bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
TOOLCHAIN_BIN="${TOOLCHAIN_BIN:-/home/mafei/host-tools/gcc/riscv64-linux-musl-x86_64/bin}"
SDK_ROOT="${SDK_ROOT:-/home/mafei/LicheeRV_Nano_Build/LicheeRV-Nano-Build-20260114}"
OPENCV_DIR="${OPENCV_DIR:-/home/mafei/Desktop/QuadrotorPilot/QuadrotorPilot_identify_small/opencv/opencv/install-licheerv/lib/cmake/opencv5}"
BOARD_LIBS="${BOARD_LIBS:-/home/mafei/Desktop/QuadrotorPilot/QuadrotorPilot_identify_small/build-nano/lib}"
BUILD_DIR="${BUILD_DIR:-$SCRIPT_DIR/build-nano}"
PREFIX="$TOOLCHAIN_BIN/riscv64-unknown-linux-musl-"
cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DBUILD_HOST_TESTS=OFF -DCMAKE_CXX_COMPILER="${PREFIX}g++" -DCMAKE_AR="${PREFIX}ar" -DCMAKE_RANLIB="${PREFIX}ranlib" -DSDK_ROOT="$SDK_ROOT" -DOPENCV_DIR="$OPENCV_DIR" -DBOARD_LIBS="$BOARD_LIBS"
cmake --build "$BUILD_DIR" --parallel "$(nproc)"
printf 'Nano executables:\n  %s/aim_light_test\n  %s/camera_compressed_stream_test\n  %s/camera_calibration_stream\n  %s/main\n  %s/main_test\n' "$BUILD_DIR" "$BUILD_DIR" "$BUILD_DIR" "$BUILD_DIR" "$BUILD_DIR"
printf 'Runtime bundle: %s\n' "$BUILD_DIR/lib"

#!/usr/bin/env bash
set -euo pipefail

echo "[ar_fpv] Installing Ubuntu 24.04 LTS (noble) C++20, Vulkan, DRM, Eigen3 & Codec dev dependencies..."
sudo apt-get update
sudo apt-get install -y \
  build-essential \
  clang-18 \
  cmake \
  ninja-build \
  pkg-config \
  git \
  libeigen3-dev \
  libfmt-dev \
  libspdlog-dev \
  libvulkan-dev \
  vulkan-tools \
  vulkan-validationlayers \
  glslang-tools \
  spirv-tools \
  libglfw3-dev \
  libdrm-dev \
  libgtest-dev \
  nlohmann-json3-dev \
  libapriltag-dev \
  libtinygltf-dev \
  libavcodec-dev \
  libavformat-dev \
  libavutil-dev

echo "[ar_fpv] Toolchain verification:"
cmake --version | head -n 1
ninja --version
g++ --version | head -n 1
glslangValidator --version | head -n 1
echo "[ar_fpv] Ready! Run: cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build --output-on-failure"

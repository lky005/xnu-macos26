#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

ROOT="${GITHUB_WORKSPACE:-$(cd "$(dirname "$0")/.." && pwd)}"
WORK="${ROOT}/work"
DXB="${WORK}/dxb"

if [ ! -d "${DXB}/xnu" ]; then
  bash "${ROOT}/ci/prepare.sh"
fi

mkdir -p "${ROOT}/out" "${CCACHE_DIR:-${ROOT}/.ccache}"

export MACOS_VERSION="${MACOS_VERSION:-26.5}"
export KERNEL_CONFIG="${KERNEL_CONFIG:-DEVELOPMENT}"
export ARCH_CONFIG="${ARCH_CONFIG:-ARM64}"
export MACHINE_CONFIG="${MACHINE_CONFIG:-VMAPPLE}"

if [ -d "${WORK}/kdk/KDK_${MACOS_VERSION}_25F71.kdk" ]; then
  export KDKROOT="${WORK}/kdk/KDK_${MACOS_VERSION}_25F71.kdk"
fi

# A restored cache can hold a kernel from an earlier commit; dxb skips building
# when that file exists. Remove it so make relinks from the cached objects.
rm -f "${DXB}/build/xnu.obj"/kernel.* 2>/dev/null || true

echo "build: macos=${MACOS_VERSION} kernel=${KERNEL_CONFIG} arch=${ARCH_CONFIG} machine=${MACHINE_CONFIG}"
echo "KDKROOT=${KDKROOT:-<dxb auto>}"

(
  cd "${DXB}"
  ./build.sh 2>&1 | tee "${ROOT}/out/build.log"
)

KDK_INSTALLED="/Library/Developer/KDKs/KDK_${MACOS_VERSION}_25F71.kdk"
if [ -d "${KDK_INSTALLED}" ]; then
  sudo mkdir -p "${WORK}/kdk"
  sudo ditto "${KDK_INSTALLED}" "${WORK}/kdk/KDK_${MACOS_VERSION}_25F71.kdk"
  sudo chown -R "$(id -u):$(id -g)" "${WORK}/kdk"
fi

echo "build complete"
#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

ROOT="${GITHUB_WORKSPACE:-$(cd "$(dirname "$0")/.." && pwd)}"
WORK="${ROOT}/work"
OUT="${ROOT}/out"
mkdir -p "${OUT}"

KCFG=$(printf '%s' "${KERNEL_CONFIG:-DEVELOPMENT}" | tr '[:upper:]' '[:lower:]')
KMACH=$(printf '%s' "${MACHINE_CONFIG:-VMAPPLE}" | tr '[:upper:]' '[:lower:]')
KERNEL="kernel.${KCFG}.${KMACH}"

copy_artifacts() {
  local src="$1"
  [ -e "${src}" ] || return 0
  cp -a "${src}" "${OUT}/"
}

found=0
if [ -f "${WORK}/dxb/${KERNEL}" ]; then
  copy_artifacts "${WORK}/dxb/${KERNEL}"
  found=1
else
  while IFS= read -r -d '' f; do
    copy_artifacts "${f}"
    found=1
    break
  done < <(find "${WORK}/dxb" -type f -name "${KERNEL}" -print0 2>/dev/null)
fi
[ "${found}" -eq 1 ] || { echo "package: missing ${KERNEL}" >&2; exit 1; }

kh=0
while IFS= read -r -d '' f; do
  copy_artifacts "${f}"
  kh=1
  break
done < <(find "${WORK}/dxb" -type f -name 'kernel.h' -print0 2>/dev/null)
[ "${kh}" -eq 1 ] || { echo "package: missing kernel.h" >&2; exit 1; }

for s in exp linkarguments linkarchives; do
  while IFS= read -r -d '' f; do
    copy_artifacts "${f}"
    break
  done < <(find "${WORK}/dxb" -type f -name "${KERNEL}.${s}" -print0 2>/dev/null)
done

[ -f "${OUT}/${KERNEL}" ]
[ -f "${OUT}/kernel.h" ]

{
  echo "generated: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "macos: ${MACOS_VERSION:-unknown}"
  echo "kernel: ${KERNEL_CONFIG:-unknown}"
  echo "arch: ${ARCH_CONFIG:-unknown}"
  echo "machine: ${MACHINE_CONFIG:-unknown}"
  echo "xcode: $(xcodebuild -version 2>/dev/null | tr '\n' ' ')"
  echo "sdk: $(xcrun --show-sdk-version 2>/dev/null || true)"
  echo "xnu: $(git -C "${WORK}/dxb/xnu" rev-parse HEAD 2>/dev/null || true)"
  echo "dxb: $(git -C "${WORK}/dxb" rev-parse HEAD 2>/dev/null || true)"
  if [ -n "${KDKROOT:-}" ]; then
    echo "KDKROOT: set"
  else
    echo "KDKROOT: <dxb auto>"
  fi
} > "${OUT}/build-info.txt"

: > "${OUT}/SHA256SUMS"
if command -v shasum >/dev/null; then
  while IFS= read -r -d '' f; do
    case "${f}" in
      "${OUT}/SHA256SUMS") continue ;;
    esac
    shasum -a 256 "${f}" >> "${OUT}/SHA256SUMS"
  done < <(find "${OUT}" -type f -print0)
fi

# Cache-save gate: only worth saving when the build actually compiled TUs.
# An all-cache-hit relink leaves the object tree unchanged.
rm -f "${OUT}/cache-ok"
if [ -f "${OUT}/build.log" ] && grep -q -- "-MF " "${OUT}/build.log"; then
  : > "${OUT}/cache-ok"
fi

echo "packaged:"
ls -lh "${OUT}"
#!/bin/bash
# SPDX-License-Identifier: MIT
set -euo pipefail

ROOT="${GITHUB_WORKSPACE:-$(cd "$(dirname "$0")/.." && pwd)}"
WORK="${ROOT}/work"

: "${XNU_REPO:=https://github.com/lky005/xnu-macos26.git}"
: "${XNU_COMMIT:=fa6388064f836ddf096ac610ab87730dfedf5393}"
: "${DXB_REPO:=https://github.com/blacktop/darwin-xnu-build.git}"
: "${DXB_COMMIT:=663906528d1cd5ea8fde7de6f16de73db9511549}"

echo "workspace: ${ROOT}"
echo "xnu: ${XNU_REPO} @ ${XNU_COMMIT}"
echo "dxb: ${DXB_REPO} @ ${DXB_COMMIT}"

# Fast path: the cached dxb/xnu tree already matches this commit and this
# script, so skip the clone/fetch/rsync (and its --checksum scan) entirely.
PREP_HASH=$(shasum -a 256 "${ROOT}/ci/prepare.sh" | cut -d' ' -f1)
STAMP="xnu=${XNU_COMMIT} dxb=${DXB_COMMIT} prep=${PREP_HASH}"
STAMP_FILE="${WORK}/dxb/xnu/.ci-stamp"

if [ -d "${WORK}/dxb/xnu" ] && [ -f "${STAMP_FILE}" ] &&
   [ "$(cat "${STAMP_FILE}")" = "${STAMP}" ]; then
  echo "prepare: stamp hit (${STAMP}), source sync skipped"
else
  if [ ! -d "${WORK}/dxb/.git" ]; then
    clone="${WORK}/dxb.clone"
    rm -rf "${clone}"
    git clone "${DXB_REPO}" "${clone}"
    if [ -d "${WORK}/dxb" ]; then
      rsync -a --exclude xnu --exclude build --exclude fakeroot --exclude .cache --exclude venv \
        "${clone}/" "${WORK}/dxb/"
      rm -rf "${clone}"
    else
      mv "${clone}" "${WORK}/dxb"
    fi
  fi
  git -C "${WORK}/dxb" fetch --depth 1 origin "${DXB_COMMIT}"
  git -C "${WORK}/dxb" checkout --detach "${DXB_COMMIT}"

  if [ ! -d "${WORK}/xnu-src/.git" ]; then
    rm -rf "${WORK}/xnu-src"
    git clone --filter=blob:none "${XNU_REPO}" "${WORK}/xnu-src"
  fi
  git -C "${WORK}/xnu-src" fetch --depth 1 origin "${XNU_COMMIT}"
  git -C "${WORK}/xnu-src" checkout --detach "${XNU_COMMIT}"

  cur=$(git -C "${WORK}/dxb/xnu" rev-parse HEAD 2>/dev/null || true)
  if [ "${cur}" != "${XNU_COMMIT}" ]; then
    if [ -d "${WORK}/dxb/xnu" ]; then
      # Keep unchanged files' mtimes so commit changes can build incrementally.
      rsync -a --checksum --delete "${WORK}/xnu-src/" "${WORK}/dxb/xnu/"
    else
      cp -a "${WORK}/xnu-src" "${WORK}/dxb/xnu"
    fi
  fi

  # G1 branch: built-in IONetworkingFamily needs the SDK's TargetConditionals.h.
  if [ -d "${WORK}/dxb/xnu/iokit/sweet_ionet" ]; then
    sdk=$(xcrun --sdk macosx --show-sdk-path)
    cp "${sdk}/usr/include/TargetConditionals.h" "${WORK}/dxb/xnu/iokit/sweet_ionet/"
  fi

  printf '%s\n' "${STAMP}" > "${STAMP_FILE}"
  echo "prepare: source synced, stamp written"
fi

if ! command -v gum >/dev/null || ! command -v jq >/dev/null || ! command -v cmake >/dev/null || ! command -v ninja >/dev/null || ! command -v ccache >/dev/null; then
  export HOMEBREW_NO_AUTO_UPDATE=1
  brew install jq gum xcodes cmake ninja ccache
fi

echo "prepare complete"
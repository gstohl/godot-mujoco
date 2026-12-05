#!/usr/bin/env bash
# Assert the macOS GDExtension + bundled MuJoCo runtime are universal
# (arm64 + x86_64) macOS binaries that find each other through @loader_path.
# Run on macOS after a desktop CMake build.
set -euo pipefail

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "verify_macos_binaries.sh must run on macOS (otool / lipo)." >&2
  exit 2
fi

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=scripts/pinned_versions.sh
source "$ROOT/scripts/pinned_versions.sh"
BIN="${GMJ_ADDON_BIN:-$ROOT/demo/addons/godot_mujoco/bin}/macos-universal"
MJ="$BIN/libmujoco.${MUJOCO_VERSION}.dylib"

echo "== staged files =="
ls -la "$BIN"

shopt -s nullglob
ext=( "$BIN"/libgodot_mujoco.macos.*.universal.dylib )
if [[ ${#ext[@]} -eq 0 ]]; then
  echo "FAIL: no libgodot_mujoco.macos.*.universal.dylib in $BIN" >&2
  exit 1
fi
if [[ ! -f "$MJ" ]]; then
  echo "FAIL: $MJ not staged" >&2
  exit 1
fi

for f in "${ext[@]}" "$MJ"; do
  echo
  echo "== $f =="
  lipo -info "$f"
  archs="$(lipo -archs "$f")"
  for a in arm64 x86_64; do
    if [[ " $archs " != *" $a "* ]]; then
      echo "FAIL: $f lacks $a (has: $archs)" >&2
      exit 1
    fi
  done
  otool -L "$f"
done

# The install name was rewritten after upstream signed the dylib; arm64 macOS
# refuses to load a dylib whose signature is broken, so it must verify.
codesign --verify --verbose "$MJ"

if ! otool -D "$MJ" | grep -q "@rpath/libmujoco.${MUJOCO_VERSION}.dylib"; then
  echo "FAIL: MuJoCo install name is not @rpath/libmujoco.${MUJOCO_VERSION}.dylib" >&2
  exit 1
fi
for f in "${ext[@]}"; do
  if ! otool -L "$f" | grep -q "@rpath/libmujoco.${MUJOCO_VERSION}.dylib"; then
    echo "FAIL: $f does not link @rpath/libmujoco.${MUJOCO_VERSION}.dylib" >&2
    exit 1
  fi
  if ! otool -l "$f" | grep -A2 LC_RPATH | grep -q '@loader_path'; then
    echo "FAIL: $f has no @loader_path rpath" >&2
    exit 1
  fi
  if ! nm -gU "$f" | grep -q godot_mujoco_library_init; then
    echo "FAIL: $f does not export godot_mujoco_library_init" >&2
    exit 1
  fi
done

echo
echo "MACOS BINARY CHECK: PASS"

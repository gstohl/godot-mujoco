#!/usr/bin/env bash
# Unpack the official MuJoCo macOS release (.dmg holding mujoco.framework) into
# the include/ + lib/ layout the CMake build expects from -DGMJ_MUJOCO_ROOT.
#
# CMake calls this automatically on macOS after downloading and checksum-
# verifying the .dmg; you normally never run it by hand.
#
# Usage:
#   bash scripts/extract_mujoco_macos.sh <mujoco.dmg> <dest-dir> <version>
#
# Result:
#   <dest-dir>/include/mujoco/*.h
#   <dest-dir>/lib/libmujoco.<version>.dylib   (universal2: arm64 + x86_64)
#   <dest-dir>/LICENSE, THIRD_PARTY_NOTICES
set -euo pipefail

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "extract_mujoco_macos.sh needs macOS (hdiutil / install_name_tool)." >&2
  exit 2
fi
if [[ $# -ne 3 ]]; then
  echo "usage: $0 <mujoco.dmg> <dest-dir> <version>" >&2
  exit 2
fi

DMG="$1"
DEST="$2"
VERSION="$3"
DYLIB="libmujoco.${VERSION}.dylib"

MNT="$(mktemp -d)"
cleanup() {
  hdiutil detach "$MNT" -quiet -force >/dev/null 2>&1 || true
  rmdir "$MNT" >/dev/null 2>&1 || true
}
trap cleanup EXIT

hdiutil attach "$DMG" -nobrowse -readonly -mountpoint "$MNT" -quiet

FW="$MNT/mujoco.framework/Versions/A"
if [[ ! -f "$FW/$DYLIB" ]]; then
  echo "FAIL: $DYLIB not found in mujoco.framework of $DMG" >&2
  ls -la "$FW" >&2 || true
  exit 1
fi

rm -rf "$DEST"
mkdir -p "$DEST/include/mujoco" "$DEST/lib"

# The framework keeps the public headers flat; sources include <mujoco/...>.
cp "$FW"/Headers/mj*.h "$FW"/Headers/mujoco.h "$DEST/include/mujoco/"
cp "$FW/$DYLIB" "$DEST/lib/$DYLIB"
for doc in LICENSE THIRD_PARTY_NOTICES; do
  if [[ -f "$MNT/$doc" ]]; then cp "$MNT/$doc" "$DEST/$doc"; fi
done
chmod u+w "$DEST/lib/$DYLIB"

# The framework's install name is
# @rpath/mujoco.framework/Versions/A/libmujoco.<ver>.dylib. We ship the dylib
# flat next to the extension (resolved through @loader_path), so rewrite it.
# That invalidates the upstream signature, and arm64 macOS refuses to load a
# dylib with a broken signature, so re-sign ad hoc.
install_name_tool -id "@rpath/$DYLIB" "$DEST/lib/$DYLIB"
codesign --force --sign - "$DEST/lib/$DYLIB"

echo "MuJoCo ${VERSION} (macOS universal2) extracted to $DEST"
lipo -info "$DEST/lib/$DYLIB"

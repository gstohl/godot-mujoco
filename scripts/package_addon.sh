#!/usr/bin/env bash
# Assemble the installable addon zip: addons/godot_mujoco/ with the manifest,
# scripts, licenses and the prebuilt binaries of every platform.
#
# The zip has `addons/` at its root, which is what the Godot Asset Library and
# a manual "extract into your project" install both expect.
#
# Only files the .gdextension manifest references are shipped from each
# bin/<platform>/ folder (build leftovers such as gmj_core_smoke or duplicate
# linker-name copies are dropped), and a referenced file that is missing fails
# the script — so a release can never silently lack a platform.
#
# Usage:
#   bash scripts/package_addon.sh [version]
#
# Environment:
#   GMJ_ADDON_BIN          bin root holding <platform>/ subfolders
#                          (default: demo/addons/godot_mujoco/bin)
#   GMJ_DIST_DIR           output folder (default: dist)
#   GMJ_PACKAGE_PLATFORMS  space-separated subset of platform folders to ship,
#                          e.g. "linux-x86_64" for a local test zip. Default:
#                          every platform named in the manifest.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=scripts/pinned_versions.sh
source "$ROOT/scripts/pinned_versions.sh"

VERSION="${1:-dev}"
BIN_ROOT="${GMJ_ADDON_BIN:-$ROOT/demo/addons/godot_mujoco/bin}"
DIST="${GMJ_DIST_DIR:-$ROOT/dist}"
SRC_ADDON="$ROOT/demo/addons/godot_mujoco"
STAGE="$DIST/stage"
OUT_ADDON="$STAGE/addons/godot_mujoco"
ZIP="$DIST/godot-mujoco-${VERSION}.zip"
RES_PREFIX="res://addons/godot_mujoco/"

rm -rf "$STAGE" "$ZIP" "$ZIP.sha256"
mkdir -p "$OUT_ADDON/bin"

# --- addon sources (everything tracked except the bin placeholder) ---------
while IFS= read -r f; do
  rel="${f#demo/addons/godot_mujoco/}"
  case "$rel" in bin/*) continue ;; esac
  mkdir -p "$OUT_ADDON/$(dirname "$rel")"
  cp "$ROOT/$f" "$OUT_ADDON/$rel"
done < <(git -C "$ROOT" ls-files demo/addons/godot_mujoco)

# The manifest is generated from the template so it always matches the pinned
# MuJoCo version, even if the committed copy is stale.
sed "s/@MUJOCO_VERSION@/${MUJOCO_VERSION}/g" \
  "$ROOT/cmake/godot_mujoco.gdextension.in" > "$OUT_ADDON/godot_mujoco.gdextension"
MANIFEST="$OUT_ADDON/godot_mujoco.gdextension"

# --- binaries: exactly what the manifest references ------------------------
REFS=()
while IFS= read -r ref; do REFS+=("$ref"); done < <(
  grep -o "\"${RES_PREFIX}bin/[^\"]*\"" "$MANIFEST" | tr -d '"' \
    | sed "s#^${RES_PREFIX}bin/##" | sort -u)
ALL_PLATFORMS=()
while IFS= read -r plat; do ALL_PLATFORMS+=("$plat"); done < <(
  printf '%s\n' "${REFS[@]}" | cut -d/ -f1 | sort -u)
if [[ -n "${GMJ_PACKAGE_PLATFORMS:-}" ]]; then
  read -r -a PLATFORMS <<< "$GMJ_PACKAGE_PLATFORMS"
else
  PLATFORMS=("${ALL_PLATFORMS[@]}")
fi

missing=0
for plat in "${PLATFORMS[@]}"; do
  found=0
  for ref in "${REFS[@]}"; do
    [[ "$ref" == "$plat/"* ]] || continue
    found=1
    if [[ -f "$BIN_ROOT/$ref" ]]; then
      mkdir -p "$OUT_ADDON/bin/$plat"
      cp "$BIN_ROOT/$ref" "$OUT_ADDON/bin/$ref"
    else
      echo "MISSING: bin/$ref" >&2
      missing=1
    fi
  done
  if [[ $found -eq 0 ]]; then
    echo "UNKNOWN PLATFORM: $plat (manifest has: ${ALL_PLATFORMS[*]})" >&2
    missing=1
  fi
done
if [[ $missing -ne 0 ]]; then
  echo "FAIL: the manifest references binaries that were not built." >&2
  exit 1
fi

# --- licenses --------------------------------------------------------------
cp "$ROOT/LICENSE" "$OUT_ADDON/LICENSE"
mkdir -p "$OUT_ADDON/licenses"
for doc in MUJOCO_LICENSE.txt MUJOCO_THIRD_PARTY_NOTICES.txt; do
  for plat in "${PLATFORMS[@]}"; do
    if [[ -f "$BIN_ROOT/$plat/$doc" ]]; then
      cp "$BIN_ROOT/$plat/$doc" "$OUT_ADDON/licenses/$doc"
      break
    fi
  done
done
if [[ ! -f "$OUT_ADDON/licenses/MUJOCO_LICENSE.txt" ]]; then
  echo "FAIL: no MUJOCO_LICENSE.txt staged in any platform folder." >&2
  exit 1
fi

cat > "$OUT_ADDON/VERSION.txt" <<EOT
godot-mujoco ${VERSION}
MuJoCo ${MUJOCO_VERSION}
godot-cpp ${GODOT_CPP_TAG}
Platforms: ${PLATFORMS[*]}
EOT

# --- zip -------------------------------------------------------------------
(cd "$STAGE" && zip -q -r -X "$ZIP" addons)
if command -v sha256sum >/dev/null 2>&1; then
  (cd "$DIST" && sha256sum "$(basename "$ZIP")" > "$(basename "$ZIP").sha256")
else
  (cd "$DIST" && shasum -a 256 "$(basename "$ZIP")" > "$(basename "$ZIP").sha256")
fi

echo "== $(basename "$ZIP") =="
unzip -l "$ZIP"
echo "Packaged ${#PLATFORMS[@]} platform(s): ${PLATFORMS[*]}"

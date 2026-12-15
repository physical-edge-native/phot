#!/usr/bin/env bash
# Builds Dyne at the pinned commit (git submodule third_party/dyne) and reproduces the room tutorial's MuJoCo model
# (MJCF) and its spawn file, then checks them against the CRC-32 that Dyne's own CI pins (dyne scripts/ci-check.sh,
# step 25). This is the room of phot's first effect study (docs/design/2026-12-12-first-comparison-perception.md).
# Requires: git submodules checked out, Rust with the wasm32-unknown-unknown target, bash, and Python 3.
# Usage: bash scripts/dyne_room.sh [OUT_DIR]   (default: target/dyne-room, relative to the repository root)
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT="$(pwd)"
OUT="${1:-target/dyne-room}"
case "$OUT" in /*) ;; *) OUT="$ROOT/$OUT" ;; esac

# Expected values: read from the pinned dyne's own scripts/ci-check.sh (step 25, the line that sets MJ_TUT_XML,
# MJ_TUT_SPAWN and MJ_TUT_GEOMS), so that they move with the pin and cannot drift from what Dyne's CI checks.

if [ ! -f third_party/dyne/scripts/tutorial_room.sh ]; then
  echo "dyne-room FAIL (third_party/dyne is empty: run git submodule update --init)"; exit 1
fi

PIN_LINE=$(grep -E '^MJ_TUT_XML=[0-9a-f]{8}; MJ_TUT_SPAWN=[0-9a-f]{8}; MJ_TUT_GEOMS=[0-9]+;' third_party/dyne/scripts/ci-check.sh || true)
if [ -z "$PIN_LINE" ]; then
  echo "dyne-room FAIL (no MJ_TUT_XML/MJ_TUT_SPAWN/MJ_TUT_GEOMS line in third_party/dyne/scripts/ci-check.sh)"; exit 1
fi
EXPECT_XML=$(printf '%s\n' "$PIN_LINE" | sed -E 's/.*MJ_TUT_XML=([0-9a-f]{8}).*/\1/')
EXPECT_SPAWN=$(printf '%s\n' "$PIN_LINE" | sed -E 's/.*MJ_TUT_SPAWN=([0-9a-f]{8}).*/\1/')
EXPECT_GEOMS=$(printf '%s\n' "$PIN_LINE" | sed -E 's/.*MJ_TUT_GEOMS=([0-9]+).*/\1/')
echo "expected from dyne at $(git -C third_party/dyne rev-parse --short HEAD 2>/dev/null || echo '?'): $EXPECT_GEOMS geoms, crc32 $EXPECT_XML, spawn $EXPECT_SPAWN"

rm -rf "$OUT"; mkdir -p "$OUT"
(cd third_party/dyne && bash scripts/tutorial_room.sh --sim-only --out "$OUT/tutorial") > "$OUT/tutorial.log" 2>&1 \
  || { tail -n 30 "$OUT/tutorial.log"; echo "dyne-room FAIL (Dyne's room tutorial did not run)"; exit 1; }

PYTHON=$(command -v python3 || command -v python)
"$PYTHON" - "$OUT/tutorial/room_mujoco.xml" "$OUT/tutorial/room_mujoco_spawn.json" \
  "$EXPECT_XML" "$EXPECT_SPAWN" "$EXPECT_GEOMS" <<'PY'
import sys, zlib
xml_path, spawn_path, want_xml, want_spawn, want_geoms = sys.argv[1:6]
def crc(path):
    with open(path, "rb") as f:
        return format(zlib.crc32(f.read()) & 0xFFFFFFFF, "08x")
xml = open(xml_path, "rb").read().decode("utf-8")
# geoms in the world body only (the <default> block also has a <geom> element)
geoms = xml.split("<worldbody>", 1)[1].count("<geom")
got_xml, got_spawn = crc(xml_path), crc(spawn_path)
ok = got_xml == want_xml and got_spawn == want_spawn and geoms == int(want_geoms)
print(f"room MJCF: {geoms} geoms, crc32 {got_xml}; spawn crc32 {got_spawn} "
      f"(pinned: {want_geoms} geoms, {want_xml}, {want_spawn})")
print("dyne-room PASS" if ok else "dyne-room FAIL")
sys.exit(0 if ok else 1)
PY

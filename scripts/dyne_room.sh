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

# Pinned values, from dyne scripts/ci-check.sh step 25 at the pinned commit
EXPECT_XML=3fbbe905
EXPECT_SPAWN=39f2dcfa
EXPECT_GEOMS=158

if [ ! -f third_party/dyne/scripts/tutorial_room.sh ]; then
  echo "dyne-room FAIL (third_party/dyne is empty: run git submodule update --init)"; exit 1
fi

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

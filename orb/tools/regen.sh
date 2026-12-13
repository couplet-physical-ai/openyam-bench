#!/usr/bin/env bash
# Regenerate the arm + bracket OrbLang and copy the meshes from assets/openyam
# (URDF + specs/openyam.yaml are the source of truth). Run from anywhere; needs python3 + PyYAML.
set -euo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
lib="$repo/orb/anvil-openyam"
rm -rf "$lib/meshes/openyam"
mkdir -p "$lib/meshes/openyam"
cp -r "$repo/assets/openyam/meshes/visual" "$repo/assets/openyam/meshes/collision" "$lib/meshes/openyam/"
cp "$repo/orb/tools/MESH_LICENSE.txt" "$lib/meshes/openyam/LICENSE"
python3 "$repo/orb/tools/urdf2orb.py" "$repo/assets/openyam/urdf/openyam.urdf" --spec "$repo/specs/openyam.yaml" \
  --meshes meshes/openyam --out "$lib/openyam.gen.orb"
python3 "$repo/orb/tools/urdf2orb.py" "$repo/assets/openyam/urdf/openyam_bimanual.urdf" --spec "$repo/specs/openyam.yaml" \
  --meshes meshes/openyam --out "$lib/bracket.gen.orb" --links bracket --part-prefix openyam_ --frames-name openyam_bracket_frames
python3 "$repo/orb/tools/bracket_variants.py" "$repo/specs/openyam.yaml" "$repo/assets/openyam/meshes" "$lib/bracket_variants.gen.orb"

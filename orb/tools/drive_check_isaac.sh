#!/usr/bin/env bash
# Run drive_check_isaac.py on the GPU box against a project's build/isaac/ and pull the result.
#   orb/tools/drive_check_isaac.sh orb/openyam-bimanual-bench orb/validation/bench-drive-isaac [host]
set -euo pipefail
proj="$(cd "$1" && pwd)"; out="$2"; host="${3:-gpu-box}"
py="${ISAAC_PYTHON:-/opt/isaacsim-5.1/python.sh}"
rdir="/tmp/orb-yam-check/$(basename "$proj")"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 "$host")
timeout 60 "${SSH[@]}" "mkdir -p $rdir"
timeout 600 rsync -az --delete -e "ssh -o BatchMode=yes -o ConnectTimeout=10" "$proj/build/isaac/" "$host:$rdir/isaac/"
timeout 60 rsync -az -e "ssh -o BatchMode=yes -o ConnectTimeout=10" "$(dirname "$0")/drive_check_isaac.py" "$host:$rdir/"
# one headless Isaac run at a time on the shared box (the lock orb's own renders take)
timeout 1800 "${SSH[@]}" "cd $rdir && flock -w 1500 /tmp/orb-isaac-lock env OMNI_KIT_ACCEPT_EULA=YES ACCEPT_EULA=Y PRIVACY_CONSENT=Y $py drive_check_isaac.py isaac/scene.usda --out $rdir/out/check ${CAMERA:+--camera $CAMERA} 2>&1 | grep -E 'ORBCHECK|Error|error|Traceback|drive_check' | tail -20"
mkdir -p "$(dirname "$out")"
timeout 300 rsync -az -e "ssh -o BatchMode=yes -o ConnectTimeout=10" "$host:$rdir/out/check.png" "$out.png"
timeout 300 rsync -az -e "ssh -o BatchMode=yes -o ConnectTimeout=10" "$host:$rdir/out/check.json" "$out.json"
echo "wrote $out.png $out.json"

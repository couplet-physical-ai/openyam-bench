#!/usr/bin/env bash
# render_remote.sh - run scenes/tools/render_still.py on a GPU box from a workstation.
#
# Usage:
#   scenes/tools/render_remote.sh [-o LOCAL_OUT] [-t TIMEOUT_S] [-m MIN_FREE_MIB] [-w GPU_WAIT_S] \
#       -- <render_still.py args except --out>
#
# Example:
#   scenes/tools/render_remote.sh -o renders/stills -- \
#       --stage scenes/bench.usda --view hero:2.5,-2,1.6:0,0,0.8:24 --mode rt,pt
#
# What it does (every step bounded, nothing interactive):
#   1. rsync the repo's scenes/ (and assets/ if non-empty) to $HOST:$RROOT/ (default
#      gpu-box:~/openyam-bench-yw/). Relative --stage paths resolve against that root.
#   2. Start a detached job (setsid + nohup) that takes the shared flock /tmp/yam-gpu-render.lock
#      (one Isaac/RTX launch across ALL openyam threads at a time; yam-pour has priority), waits up
#      to GPU_WAIT_S for MIN_FREE_MIB (default 12000, never below 8000) of free GPU memory, then runs
#      `timeout TIMEOUT_S /opt/IsaacSim/python.sh scenes/tools/render_still.py ... --out <job dir>`.
#   3. Poll (bounded) until the job writes its exit code, then rsync PNG/NPY/JSON/log back.
#   Measured: 4K RT ~10-12 GB, 4K RT+PT with OptiX denoiser ~17 GB peak.
#   Ctrl-C kills only the job's own process group (by the PID recorded at launch).
#
# The box is shared (other users' Kit/Isaac processes): this script never kills anything it did
# not start and never uses pattern kills.
set -euo pipefail

HOST=${RENDER_HOST:-gpu-box}
RROOT=${RENDER_ROOT:-openyam-bench-yw}          # relative to remote $HOME
OUT=renders/remote
TIMEOUT_S=1800
MIN_FREE_MIB=12000
GPU_WAIT_S=900
CONCURRENT=0
while getopts "o:t:m:w:ch" opt; do
  case $opt in
    o) OUT=$OPTARG ;; t) TIMEOUT_S=$OPTARG ;; m) MIN_FREE_MIB=$OPTARG ;; w) GPU_WAIT_S=$OPTARG ;;
    c) CONCURRENT=1 ;;  # skip the shared lock (only with the lock holder's OK); forces >= 16 GB free
    h) sed -n '2,22p' "$0"; exit 0 ;; *) exit 2 ;;
  esac
done
shift $((OPTIND - 1))
[[ ${1:-} == -- ]] && shift
(( MIN_FREE_MIB >= 8000 )) || { echo "-m must be >= 8000 MiB (shared-box rule)" >&2; exit 2; }
(( CONCURRENT == 0 || MIN_FREE_MIB >= 16000 )) || MIN_FREE_MIB=16000

[[ $# -gt 0 ]] || { sed -n '2,22p' "$0"; exit 2; }
for a in "$@"; do [[ $a == --out* ]] && { echo "do not pass --out; use -o" >&2; exit 2; }; done

REPO=$(cd "$(dirname "$0")/../.." && pwd)
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 "$HOST")
export GIT_TERMINAL_PROMPT=0
JOB=$(date -u +%Y%m%dT%H%M%SZ)-$$
RJOB=$RROOT/render-jobs/$JOB

echo "[render_remote] sync $REPO -> $HOST:~/$RROOT/"
timeout 60 "${SSH[@]}" "mkdir -p ~/$RJOB"
SYNC=(scenes)
[[ -d $REPO/assets ]] && [[ -n $(find "$REPO/assets" -mindepth 1 -not -name .gitkeep -print -quit) ]] && SYNC+=(assets)
(cd "$REPO" && timeout 900 rsync -az --delete --exclude '__pycache__' --exclude 'render-jobs' \
  -e "ssh -o BatchMode=yes -o ConnectTimeout=10" --relative "${SYNC[@]}" "$HOST:$RROOT/")

ARGS=$(printf '%q ' "$@")
# job script: shared GPU flock -> GPU memory gate -> bounded render
timeout 60 "${SSH[@]}" "cat > ~/$RJOB/job.sh" <<EOF
#!/usr/bin/env bash
cd ~/$RROOT
exec 9>>/tmp/yam-gpu-render.lock   # shared GPU lock for every openyam thread (yam-pour has priority)
if (( $CONCURRENT == 0 )) && ! flock -w $GPU_WAIT_S 9; then echo "lock busy for ${GPU_WAIT_S}s" >&2; echo 75 > ~/$RJOB/exit; exit 75; fi
deadline=\$((SECONDS + $GPU_WAIT_S))
while :; do
  free=\$(timeout 20 nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1 | tr -d ' ')
  echo "[job] GPU free \${free} MiB (need $MIN_FREE_MIB)"
  [[ -n \$free && \$free -ge $MIN_FREE_MIB ]] && break
  if (( SECONDS >= deadline )); then echo "GPU memory gate timed out" >&2; echo 76 > ~/$RJOB/exit; exit 76; fi
  sleep 30
done
# timeout leads its own process group (pid == pgid): render.pid lets Ctrl-C kill exactly that group
timeout -k 30 $TIMEOUT_S /opt/IsaacSim/python.sh scenes/tools/render_still.py $ARGS --out ~/$RJOB/out &
echo \$! > ~/$RJOB/render.pid
wait \$!
rc=\$?
timeout 20 nvidia-smi --query-gpu=memory.used,memory.free --format=csv >> ~/$RJOB/gpu_after.txt 2>&1
echo \$rc > ~/$RJOB/exit
EOF

# not "cd && setsid ... &": that backgrounds a subshell which keeps the ssh channel open
PID=$(timeout 60 "${SSH[@]}" "cd ~/$RJOB || exit 1; setsid nohup bash job.sh > job.log 2>&1 < /dev/null & echo \$!")
echo "[render_remote] job $JOB started on $HOST (pgid $PID); log: ~/$RJOB/job.log"
cleanup() {
  echo "[render_remote] interrupted: killing job process group $PID on $HOST" >&2
  timeout 30 "${SSH[@]}" "r=\$(cat ~/$RJOB/render.pid 2>/dev/null); kill -TERM -- -$PID \${r:+-\$r} 2>/dev/null; \
    sleep 8; kill -KILL -- -$PID \${r:+-\$r} 2>/dev/null; true" || true
  exit 130
}
trap cleanup INT TERM

limit=$((GPU_WAIT_S * 2 + TIMEOUT_S + 120))
start=$SECONDS
shown=0
while :; do
  sleep 15
  # one round trip: new log lines since last poll (filtered), line count, exit code (if done)
  st=$(timeout 30 "${SSH[@]}" "cd ~/$RJOB; n=\$(wc -l < job.log 2>/dev/null || echo 0); \
    sed -n '$((shown + 1)),'\$n'p' job.log 2>/dev/null | grep -E '^\[(job|render_still)\]|Traceback' ; \
    echo \"@@ \$n \$(cat exit 2>/dev/null)\"" || true)
  meta=$(grep '^@@ ' <<<"$st" | tail -1 || true)
  grep -v '^@@ ' <<<"$st" || true
  read -r _ n rc <<<"${meta:-@@ $shown}" || true
  shown=${n:-$shown}
  [[ -n ${rc:-} ]] && break
  if (( SECONDS - start > limit )); then echo "[render_remote] gave up waiting after ${limit}s" >&2; cleanup; fi
done
trap - INT TERM

mkdir -p "$OUT"
timeout 900 rsync -az -e "ssh -o BatchMode=yes -o ConnectTimeout=10" \
  "$HOST:$RJOB/out/" "$HOST:$RJOB/job.log" "$HOST:$RJOB/gpu_after.txt" "$OUT/" 2>/dev/null || true
# RTX logs GPU OOM / NGX failures but keeps going and writes a (possibly broken) image
if [[ $rc == 0 ]] && grep -qE 'Out of GPU memory|cudaErrorMemoryAllocation|NGX CreateFeature failed' "$OUT/job.log" 2>/dev/null; then
  echo "[render_remote] WARNING: GPU out-of-memory errors in job.log; images may be wrong (box busy?)" >&2
  rc=3
fi
echo "[render_remote] exit $rc; results in $OUT:"
ls -la "$OUT"
exit "$rc"

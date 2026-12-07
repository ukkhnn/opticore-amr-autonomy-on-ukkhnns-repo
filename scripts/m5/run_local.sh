#!/usr/bin/env bash
# Run a committed development revision with the existing Humble/Fortress CPU image.
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd -P)
suite=${1:-all}
[[ $# -le 1 ]] || { echo "Expected at most one suite name." >&2; exit 2; }
case "$suite" in paired|baseline|blockage|all|faults|pair|fleet|transport|sequence|selected|m6-smoke|m6-preflight|m6-primary|m6-reference|m6-development|m6-confirm-primary|m6-confirm-reference|m6-replication-primary|m6-replication-reference|m6-multiroute-primary|m6-multiroute-reference|m6-worldchecked-preflight|m6-worldchecked-primary|m6-worldchecked-reference|m6-sixth-preflight|m6-sixth-primary|m6-sixth-reference|m6-seventh-preflight|m6-seventh-primary|m6-seventh-reference) ;; *) echo "Usage: $0 [paired|baseline|blockage|all|faults|pair|fleet|transport|sequence|selected|m6-smoke|m6-preflight|m6-primary|m6-reference|m6-development|m6-confirm-primary|m6-confirm-reference|m6-replication-primary|m6-replication-reference|m6-multiroute-primary|m6-multiroute-reference|m6-worldchecked-preflight|m6-worldchecked-primary|m6-worldchecked-reference|m6-sixth-preflight|m6-sixth-primary|m6-sixth-reference|m6-seventh-preflight|m6-seventh-primary|m6-seventh-reference]" >&2; exit 2;; esac
if [[ $suite == selected ]]; then
  [[ -n ${M6_SELECTION_REPORT:-} && -z ${M5_SEED:-} && -z ${M5_CANDIDATE_SET:-} ]] || {
    echo "Set M6_SELECTION_REPORT to the committed winner report for the selected suite." >&2; exit 2;
  }
elif [[ -n ${M6_SELECTION_REPORT:-} ]]; then
  echo "M6_SELECTION_REPORT requires the selected suite." >&2; exit 2
fi
if [[ $suite == m6-preflight || $suite == m6-primary || $suite == m6-reference || $suite == m6-replication-* || $suite == m6-multiroute-* || $suite == m6-worldchecked-* || $suite == m6-sixth-* || $suite == m6-seventh-* ]]; then
  [[ -n ${M6_OPERATIONS_REPORT:-} ]] || { echo "Set M6_OPERATIONS_REPORT to the selected winner's committed seven-condition report." >&2; exit 2; }
fi
if [[ ( $suite == m6-confirm-* || $suite == m6-replication-* || $suite == m6-multiroute-* || $suite == m6-worldchecked-* || $suite == m6-sixth-* || $suite == m6-seventh-* ) && -z ${M6_DEVELOPMENT_GATE:-} ]]; then
  echo "Set M6_DEVELOPMENT_GATE to the committed eight-mission candidate development report." >&2
  exit 2
fi
kit=${M5_PILOT_KIT:-"$repo/.cowork/m5/input/kit.tgz"}
candidates=${M5_RUNS:-"$repo/.cowork/m4-mixed/runs"}
image=${M5_IMAGE:-opticore-m2-local:humble-fortress}
test -r "$kit" || { echo "Set M5_PILOT_KIT to the M2 661ebc8 pilot archive." >&2; exit 2; }
kit=$(cd "$(dirname "$kit")" && pwd -P)/$(basename "$kit")
test "$(shasum -a 256 "$kit" | cut -d' ' -f1)" = 97e3cc308e0ffb9dd24bfd856bcff7a6ac8c2295fec34012e577ddab351e3aed || {
  echo "Pilot archive checksum differs from the pinned M2 archive." >&2; exit 2;
}
docker info --format 'Engine: {{.OperatingSystem}} / {{.Architecture}}'
image_id=$(docker image inspect "$image" --format '{{.Id}}')
runs_dir="$repo/.cowork/m5"
mkdir -p "$runs_dir"
run=$(mktemp -d "$runs_dir/live-XXXXXXXX")
mkdir "$run/input" "$run/output"
if [[ $suite == all || $suite == fleet || $suite == selected ]]; then
  if [[ -n ${M5_UPSTREAM_REPO:-} ]]; then
    git -C "$M5_UPSTREAM_REPO" archive --format=tar --output="$run/input/fleet.tar" \
      e8c9197ac2801c2770c83a7ee696b2b992d473b8 ros2_ws/src/amr_fleet
  else
    cp "${M5_FLEET_ARCHIVE:-$runs_dir/input/fleet.tar}" "$run/input/fleet.tar" || {
      echo "Set M5_UPSTREAM_REPO to the opticore-amr checkout for the fleet manager trial." >&2; exit 2;
    }
    test "$(shasum -a 256 "$run/input/fleet.tar" | cut -d' ' -f1)" = 450e0b9a8615df8dc6f8003a0e1713786176a11af07404fb7d89091f731561ed || {
      echo "Fleet package archive checksum mismatch." >&2; exit 2;
    }
  fi
fi
git -C "$repo" bundle create "$run/input/autonomy.bundle" HEAD
read -r revision bundle_ref < <(git -C "$repo" bundle list-heads "$run/input/autonomy.bundle" HEAD)
[[ $bundle_ref == HEAD ]]
printf '%s\n' "$revision" > "$run/input/revision"
if [[ $suite == m6-development ]]; then
  python3 "$repo/scripts/m6/snapshot_development.py" "$run/input"
fi
study_mount=()
if [[ $suite == m6-* ]]; then
  seeds=()
  if [[ $suite == m6-smoke || $suite == m6-preflight || $suite == m6-development ]]; then
    study_dir="$run/output/study"
  elif [[ $suite == m6-seventh-* ]]; then
    study_dir=${M6_SEVENTH_DIR:-"$repo/.cowork/m6/seventh"}
    # Protect prior raw roots even if a host override or symlink points into one.
    python3 - "$repo/.cowork/m6" "${M6_SIXTH_DIR:-$repo/.cowork/m6/sixth}" "$study_dir" <<'PYTHON'
from pathlib import Path
import sys
studies, sixth, destination = map(lambda name: Path(name).resolve(), sys.argv[1:])
legacy = [sixth, *(studies/name for name in ("gazebo", "confirmation", "replication", "multiroute", "worldchecked", "sixth"))]
if any(destination == path or path in destination.parents or destination in path.parents for path in legacy):
    raise SystemExit("Seventh study requires a separate raw-data directory.")
PYTHON
  elif [[ $suite == m6-sixth-* ]]; then
    study_dir=${M6_SIXTH_DIR:-"$repo/.cowork/m6/sixth"}
  elif [[ $suite == m6-worldchecked-* ]]; then
    study_dir=${M6_WORLDCHECKED_DIR:-"$repo/.cowork/m6/worldchecked"}
  elif [[ $suite == m6-multiroute-* ]]; then
    study_dir=${M6_MULTIROUTE_DIR:-"$repo/.cowork/m6/multiroute"}
  elif [[ $suite == m6-replication-* ]]; then
    study_dir=${M6_REPLICATION_DIR:-"$repo/.cowork/m6/replication"}
  elif [[ $suite == m6-confirm-* ]]; then
    study_dir="$repo/.cowork/m6/confirmation"
  else
    study_dir="$repo/.cowork/m6/gazebo"
  fi
  mkdir -p "$study_dir"
  study_dir=$(cd "$study_dir" && pwd -P)
  study_mount=(--mount "type=bind,source=$study_dir,target=/study")
elif [[ $suite == selected ]]; then
  winner=$(git -C "$repo" cat-file blob "$revision:$M6_SELECTION_REPORT" | python3 -c 'import json, sys; print(json.load(sys.stdin)["selected_seed"])')
  case "$winner" in 7|19|31|43|55) seeds=("$winner");; *) echo "Invalid selected seed." >&2; exit 2;; esac
else
  seeds=(7 19 31)
fi
mkdir -p "$run/input/candidates"
for seed in ${seeds[@]+"${seeds[@]}"}; do
  mkdir -p "$run/input/candidates/$seed"
  cp -R "$candidates/$seed/bundle" "$run/input/candidates/$seed/"
done
echo "$image_id" > "$run/output/docker-image-id"
echo "Results: $run/output"
# Parse the exit with the long-running pipeline so concurrent checkout edits
# cannot change how this already-started session reports its result.
{
  docker run --rm --init --shm-size=1g \
    --mount "type=bind,source=$kit,target=/pilot.tgz,readonly" \
    --mount "type=bind,source=$run/input,target=/input,readonly" \
    --mount "type=bind,source=$run/output,target=/results" \
    ${study_mount[@]+"${study_mount[@]}"} -e M6_OPERATIONS_REPORT="${M6_OPERATIONS_REPORT:-}" \
    -e M6_SELECTION_REPORT="${M6_SELECTION_REPORT:-}" -e M5_SEED="${M5_SEED:-}" -e M5_CANDIDATE_SET="${M5_CANDIDATE_SET:-}" \
    -e M6_DEVELOPMENT_GATE="${M6_DEVELOPMENT_GATE:-}" \
    -e M5_FOLLOWUP_NAVIGATION="${M5_FOLLOWUP_NAVIGATION:-}" \
    -e M6_DEV_MODE="${M6_DEV_MODE:-candidate}" -e M6_DEV_MISSIONS="${M6_DEV_MISSIONS:-}" \
    -e LIBGL_ALWAYS_SOFTWARE=1 -e GALLIUM_DRIVER=llvmpipe \
    "$image_id" bash -ec '
      cd /tmp
      tar -xzf /pilot.tgz
      (cd m2-pilot && sha256sum --quiet -c SHA256SUMS)
      if test -e /input/fleet.tar; then tar -xf /input/fleet.tar -C m2-pilot/upstream; fi
      git init -q autonomy
      cd autonomy
      git fetch -q /input/autonomy.bundle HEAD
      git checkout -q --detach FETCH_HEAD
      test "$(git rev-parse HEAD)" = "$(cat /input/revision)"
      if test "$1" = m6-development; then tar -xf /input/development.tar; fi
      exec xvfb-run -a -s "-screen 0 1280x720x24" bash scripts/m5/run_on_humble.sh /tmp/m2-pilot/upstream /input/candidates /results/trials "$1"
    ' m5 "$suite" 2>&1 | tee "$run/output/session.log"
  exit 0
}

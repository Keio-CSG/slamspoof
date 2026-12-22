#!/usr/bin/env bash
# Offline evaluation on the authors' recorded bag: SMVS, edited copies of the recorded clouds, SLAM error.
# env: BAG (default /data/10_11.bag), OUT (default a fresh temporary directory), ALGOS ("kiss" or "kiss aloam"),
#      REPEATS (default 1), PLACEMENTS (comma-separated ids, default one per SMVS bin; "" = all 16),
#      SMVS_MIN_Z / SMVS_MAX_RANGE (points dropped before scoring, default -0.5 / 30 m; "-inf" / "inf" = the released
#      scoring, which leaves the two upper bins empty on this bag), FIX_ANGLES=1 (see edit_cloud in docker/common.py).
set -eo pipefail
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
export OUT="${OUT:-$(mktemp -d)}" OMP_NUM_THREADS=1
export SMVS_MIN_Z="${SMVS_MIN_Z:--0.5}" SMVS_MAX_RANGE="${SMVS_MAX_RANGE:-30}" PLACEMENTS="${PLACEMENTS-0,4,8,12}"
here="$(cd "$(dirname "$0")" && pwd)"
if [ ! -f "${BAG:-/data/10_11.bag}" ]; then
  echo "bag not found: run docker/fetch_data.sh <data> and mount it with -v <data>:/data:ro"
  exit 2
fi
roscore >/dev/null 2>&1 &
core=$!
trap 'kill $core' EXIT
sleep 4
python3 "$here/prepare.py"
for algo in ${ALGOS:-kiss}; do
  ALGO="$algo" python3 "$here/simulate.py"
done
python3 "$here/report.py"

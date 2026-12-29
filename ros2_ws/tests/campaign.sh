#!/usr/bin/env bash
# Source Jazzy and this overlay first. Run from an isolated Linux simulation environment.
set -eo pipefail
cd "$(dirname "$0")/../.."
command -v ros2 >/dev/null
ros2 pkg prefix selene_ros
python3 ros2_ws/export_site.py
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
root="$PWD/results/v5/jazzy-$(date '+%Y%m%d-%H%M%S')"
mkdir -p "$root"
pid=
cleanup() {
    if [[ -n "$pid" ]]; then
        kill -TERM -- "-$pid" 2>/dev/null || true
        wait "$pid" || true
        pid=
    fi
}
trap cleanup EXIT
reps="${1:-5}"
[[ "$reps" =~ ^[1-5]$ ]] || exit 2
for ((i=0;i<reps;i++)); do
    seed=$((5100+i))
    for fault in nominal lost_command delayed imu_loss bad_scan low_battery; do
        export ROS_DOMAIN_ID=$((40+(++run)))
        name="$root/$seed-$fault"
        # A dedicated process group isolates this launch and its children for cleanup.
        setsid ros2 launch selene_ros selene.launch.py dem:="$PWD/results/v5/ros/Site01-13.csv" \
            seed:="$seed" fault:="$fault" >"$name.log" 2>&1 &
        pid=$!
        if ! timeout 100s python3 ros2_ws/tests/middleware.py "$fault" "$seed" "$name.json"; then
            tail -n 70 "$name.log"
            exit 1
        fi
        cleanup
    done
done
echo "Live acceptance evidence saved in $root"

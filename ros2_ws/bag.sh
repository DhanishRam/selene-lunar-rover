#!/usr/bin/env bash
# Use a simulation-only ROS_DOMAIN_ID. Shut down the live graph before playback.
set -eo pipefail
: "${ROS_DOMAIN_ID:?Set the domain for your isolated simulation first}"
case "$1" in
    record)
        exec ros2 bag record -o "${2:?Provide a new bag directory}" \
          /clock /tf /tf_static /robot_description /diagnostics \
          /selene/{imu,scan,odom,joint_states,cmd_vel,request,battery_state,slip_status,terrain_map,planned_path,landmark,estimated_pose,mission_status,safety_status}
        ;;
    play)
        # The recorded /clock is authoritative. Do not add a second generated clock.
        exec ros2 bag play "${2:?Provide an existing bag directory}" \
          --remap /selene/cmd_vel:=/replay/cmd_vel /selene/request:=/replay/request
        ;;
    *) echo "Usage: $0 record|play BAG_PATH" >&2; exit 2 ;;
esac

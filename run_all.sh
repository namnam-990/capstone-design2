#!/usr/bin/env bash
# Start the course, perception, and contact recorder under one process group.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" != "--session" ]]; then
    exec setsid --wait bash "$here/run_all.sh" --session "${1:-gui}"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-capstone_full}"
[[ "$GZ_PARTITION" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "Invalid GZ_PARTITION" >&2; exit 2; }
state="${XDG_RUNTIME_DIR:-/tmp}/capstone-${UID}-${GZ_PARTITION}"
if ! mkdir "$state"; then
    echo "A session already exists for $GZ_PARTITION. Run stop.sh first." >&2
    exit 1
fi
stop_session() {
    trap '' TERM INT
    if [[ -n "${world:-}" ]]; then
        kill -INT "$world" 2>/dev/null || true
    fi
    # Gazebo puts its server and GUI in separate process groups inside this session.
    while read -r child; do
        if [[ "$child" != "$$" ]]; then
            kill -TERM "$child" 2>/dev/null || true
        fi
    done < <(ps -s "$$" -o pid=)
    # Some workers outlive the launch parent after receiving TERM.
    sleep 2
    mapfile -t workers < <(ps -s "$$" -o pid=,stat= | awk '$2 !~ /^Z/ {print $1}')
    for child in "${workers[@]}"; do
        if [[ "$child" != "$$" && "$(ps -p "$child" -o sid= | tr -d ' ')" == "$$" ]]; then
            kill -KILL "$child" 2>/dev/null || true
        fi
    done
    wait || true
    rm -f "$state/group"
    rmdir "$state"
}
trap stop_session EXIT
trap 'exit 0' TERM INT
printf '%s %s\n' "$$" "$(awk '{print $22}' "/proc/$$/stat")" > "$state/group"

course="${TP_COURSE_ROOT:-$here/course/term}"
if [[ -z "$course" ]]; then
    roots=("$here"/../1_2026-2*/60-*)
    course="${roots[0]}"
    if grep -q $'\r$' "$course/TP_haeyang/run_haeyang.sh"; then
        linux_roots=("$HOME"/Capstone-Design/1_2026-2*/60-*)
        if [[ -f "${linux_roots[0]}/TP_haeyang/run_haeyang.sh" ]]; then
            course="${linux_roots[0]}"
        fi
    fi
fi
[[ -f "$course/TP_haeyang/run_haeyang.sh" ]] || { echo "Course folder not found; set TP_COURSE_ROOT." >&2; exit 1; }
if grep -q $'\r$' "$course/TP_haeyang/run_haeyang.sh"; then
    echo "Shell scripts need LF line endings. Set TP_COURSE_ROOT to a WSL checkout." >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
source "${TP_VRX_INSTALL:-$HOME/vrx_ws/install}/setup.bash"
results="${TP_RESULTS_DIR:-$here/results/margin_run}"
mkdir -p "$results"
python3 -u "$here/mission_observer.py" "$course/TP_vrx_lite" \
    --timing "$results/world_time.json" > "$results/full_observer.log" 2>&1 &
observer=$!
PYTHONUNBUFFERED=1 ros2 topic echo /vrx/contacts ros_gz_interfaces/msg/Contacts \
    --no-daemon --qos-reliability best_effort --filter 'bool(m.contacts)' \
    > "$results/full_contacts.log" &
contacts=$!
(
    ros2 topic echo /wamv/thrusters/left/thrust std_msgs/msg/Float64 \
        --no-daemon --once --filter 'm.data>10'
    gz topic -t /vrx/release -m gz.msgs.Empty -p ''
) &
bash "$course/TP_haeyang/run_haeyang.sh" lite "${2:-gui}" &
world=$!
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION"
echo "Start TP_margin_vrx.slx after VRX shows the boat at the start line."
wait -n "$world" "$observer" "$contacts"

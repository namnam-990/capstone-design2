#!/usr/bin/env bash
# Ask the run_all.sh session leader to stop its children.
set -euo pipefail
partition="${GZ_PARTITION:-capstone_full}"
[[ "$partition" =~ ^[A-Za-z0-9_.-]+$ ]] || exit 2
state="${XDG_RUNTIME_DIR:-/tmp}/capstone-${UID}-${partition}"
if [[ ! -f "$state/group" ]]; then
    echo "No session for $partition."
    exit 0
fi
read -r pid started < "$state/group"
[[ "$pid" =~ ^[1-9][0-9]+$ && "$started" =~ ^[0-9]+$ ]] || exit 1
if [[ -r "/proc/$pid/stat" && "$(awk '{print $22}' "/proc/$pid/stat")" == "$started" ]]; then
    kill -TERM "$pid"
else
    rm -f "$state/group"
    rmdir "$state"
fi

#!/usr/bin/env bash
#
# Builds ROS 2 interface packages into a host overlay that r2r compiles against: always
# nervros_interfaces, plus the robot's own interface packages given as source directories.
#
#   ./scripts/build-overlay.sh ~/grove-g1/workspace/src/g1_msgs ~/grove-g1/workspace/src/canopy/canopy_msgs
#
# The overlay lives in ${NERVROS_OVERLAY:-~/.cache/nervros/overlay}; scripts/ros-env.sh sources it.
set -euo pipefail

if [[ "${1:-}" == -h || "${1:-}" == --help ]]; then
    echo "usage: $0 [interface package directory...]"
    exit 0
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
readonly ROOT
readonly OVERLAY="${NERVROS_OVERLAY:-${HOME}/.cache/nervros/overlay}"
readonly ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash}"

# ROS setup files read unset variables, so nounset is off while they run.
set +u
# shellcheck source=/dev/null
source "${ROS_SETUP}"
set -u
# A mistyped path to a directory would build nervros_interfaces alone and succeed, and the
# robot's types would show up missing only later.
for path in "$@"; do
    if [[ ! -f "${path}/package.xml" ]]; then
        echo "build-overlay.sh: ${path} is not a ROS package (no package.xml)" >&2
        exit 2
    fi
done
# The watchdog runs on the robot, not beside the agent: only the interfaces are built here.
colcon --log-base "${OVERLAY}/log" build \
    --base-paths "${ROOT}/ros" "$@" --packages-skip nervros_watchdog \
    --build-base "${OVERLAY}/build" --install-base "${OVERLAY}/install" \
    --parallel-workers 2 --event-handlers console_cohesion- summary+

# r2r writes its message bindings when its build script runs, which cargo repeats only when
# AMENT_PREFIX_PATH and the like change, never when an interface does: the old bindings would read
# the new messages with the old layout and crash. A changed interface cleans r2r instead.
readonly STAMP="${OVERLAY}/interfaces.sha256"
sum=$(find "${OVERLAY}/install" -path '*/share/*' \
    \( -name '*.msg' -o -name '*.srv' -o -name '*.action' \) -print0 |
    sort -z | xargs -0 -r sha256sum | sha256sum | cut -d ' ' -f 1)
if [[ ! -f "${STAMP}" || "$(< "${STAMP}")" != "${sum}" ]]; then
    # Both profiles: a release build would keep the old bindings, and the stamp would then stop
    # a later run from cleaning them.
    if (cd "${ROOT}" && cargo clean --offline -p r2r -p r2r_msg_gen &&
        cargo clean --offline --release -p r2r -p r2r_msg_gen); then
        echo "${sum}" > "${STAMP}"
        echo "build-overlay.sh: interfaces changed; the next cargo build regenerates r2r's bindings"
    else
        echo "build-overlay.sh: interfaces changed; run 'cargo clean -p r2r -p r2r_msg_gen'" \
            "before the next build" >&2
    fi
fi

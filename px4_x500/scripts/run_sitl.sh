#!/usr/bin/env bash
# PX4 SITL x500 flying on gz_ecm_battery_plugin.
#
#   PX4_DIR=~/PX4-Autopilot ./scripts/run_sitl.sh            # headless
#   PX4_DIR=~/PX4-Autopilot ./scripts/run_sitl.sh --gui      # with the GUI
#
# Requires: PX4 built for SITL (make px4_sitl), Gazebo Harmonic, the plugin
# on GZ_SIM_SYSTEM_PLUGIN_PATH, and pymavlink. Connect QGroundControl as
# usual (UDP 14550). Ctrl-C stops everything.
#
# Optional environment:
#   INITIAL_CHARGE_AH  start the pack at this charge instead of full
#   BRIDGE_ARGS        extra arguments for px4_battery_bridge.py
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${PX4_DIR:?set PX4_DIR to your PX4-Autopilot checkout}"
PX4_BUILD="${PX4_DIR}/build/px4_sitl_default"
[ -x "${PX4_BUILD}/bin/px4" ] || { echo "PX4 SITL not built: run 'make px4_sitl' in ${PX4_DIR}"; exit 1; }
PYTHON="${PYTHON:-python3}"
GUI=0
[ "${1:-}" = "--gui" ] && GUI=1

# Generated files go outside the repository.
WORK="${XDG_CACHE_HOME:-$HOME/.cache}/gz_ecm_battery_examples/px4_x500"
mkdir -p "${WORK}/models"
rm -rf "${WORK}/models/x500_ecm"
cp -r "${HERE}/models/x500_ecm" "${WORK}/models/"
if [ -n "${INITIAL_CHARGE_AH:-}" ]; then
  sed -i "s#<battery_name>pack</battery_name>#<battery_name>pack</battery_name>\n      <initial_charge>${INITIAL_CHARGE_AH}</initial_charge>#" \
      "${WORK}/models/x500_ecm/model.sdf"
fi

# PX4's default world with the x500_ecm included as x500_0.
"${PYTHON}" - "${PX4_DIR}/Tools/simulation/gz/worlds/default.sdf" "${WORK}/default.sdf" <<'PY'
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()
inc = """    <include>
      <uri>model://x500_ecm</uri>
      <name>x500_0</name>
      <pose>0 0 0.25 0 0 0</pose>
    </include>
  </world>"""
assert s.count("</world>") == 1
open(dst, "w").write(s.replace("  </world>", inc))
PY

# PX4's own Gazebo environment: models, its gz plugins and the server
# configuration that loads the IMU, barometer, magnetometer, GNSS and other
# sensor systems (PX4's worlds do not declare them).
GZ_ENV="${PX4_BUILD}/rootfs/gz_env.sh"
[ -f "${GZ_ENV}" ] || { echo "missing ${GZ_ENV}: rebuild PX4 SITL"; exit 1; }
# gz_env.sh appends to these, which fails under 'set -u' when they are unset.
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
# shellcheck disable=SC1090
. "${GZ_ENV}"
export GZ_SIM_RESOURCE_PATH="${WORK}/models:${GZ_SIM_RESOURCE_PATH}"
export GZ_IP="${GZ_IP:-127.0.0.1}"

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM

if [ "${GUI}" = 1 ]; then
  gz sim -r "${WORK}/default.sdf" &
else
  gz sim -s -r "${WORK}/default.sdf" &
fi
pids+=($!)

# Wait until the world is up.
for _ in $(seq 60); do
  gz service -i --service /world/default/scene/info >/dev/null 2>&1 && break
  sleep 1
done

# PX4 attaches to the existing model; its own simulated battery is off and it
# returns home at the critical battery level.
(
  cd "${PX4_BUILD}"
  PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_GZ_WORLD=default \
  PX4_GZ_MODEL_NAME=x500_0 \
  PX4_PARAM_SIM_BAT_ENABLE=0 PX4_PARAM_SIM_BAT_DRAIN=0 \
  PX4_PARAM_COM_LOW_BAT_ACT=3 \
  ./bin/px4 -d "${PX4_BUILD}/etc" -w "${WORK}/px4_rootfs" > "${WORK}/px4.log" 2>&1
) &
pids+=($!)

# shellcheck disable=SC2086
"${PYTHON}" "${HERE}/scripts/px4_battery_bridge.py" ${BRIDGE_ARGS:-} &
pids+=($!)

echo "Running. PX4 log: ${WORK}/px4.log. Ctrl-C to stop."
wait -n "${pids[@]}"

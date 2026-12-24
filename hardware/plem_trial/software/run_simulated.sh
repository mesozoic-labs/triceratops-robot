#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Starts PLEM with one of our drive files on a simulated line: no motor, no network card, no root rights.
#
#   ./run_simulated.sh ../drives/rmd_x4.yaml csv        the X4 by speed. csp: by angle. cst: by torque, output locked
#   ./run_simulated.sh ../drives/rmd_x4_x6.yaml csp     both drives on one line
#
# It needs ROS 2 Jazzy and PLEM 0.12.1, both sourced, and ecrt.h of the EtherCAT master 1.6.13. README.md says how to
# get them. If ecrt.h is not in /opt/etherlab, set ETHERLAB. Everything it writes goes to SIM_DIR, a new folder in /tmp
# if that is not set. Ctrl-C ends it. What the simulated drives received is then in $SIM_DIR/bus.csv.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
file=${1:?"Which drive file? ../drives/rmd_x4.yaml, for example"}
mode=${2:?"Which mode? csv, csp or cst"}
export SIM_DIR=${SIM_DIR:-$(mktemp -d /tmp/simulated_bus.XXXXXX)}
library=$SIM_DIR/libsimulated_bus.so

g++ -std=c++17 -O2 -Wall -Wextra -shared -fPIC -I"${ETHERLAB:-/opt/etherlab}/include" \
    "$here/simulated_bus.cpp" -o "$library"
# PLEM 0.12.1 refuses product code 0, which the real drives report. So the simulated ones report 1, and so does this
# copy of the file. With product_code_zero.patch in PLEM, STAND_IN=0 leaves it at 0, as it will be on the rig.
export SIM_PRODUCT=${STAND_IN:-1}
# The bus gets another name, so that no program meant for the simulated motors can reach real ones in the same network.
bus=sim_$(sed -n 's/^bus: { name: \([A-Za-z0-9_]*\).*/\1/p' "$file")
python3 "$here/drive_file.py" "$file" --mode "$mode" --bus "$bus" -o "$SIM_DIR/drive.yaml" \
    $([ "$SIM_PRODUCT" = 0 ] || echo "--stand-in $SIM_PRODUCT")
SIM_DRIVES=$(sed -n 's/^ *- name: \(x[46]\)$/\1/p' "$file" | paste -sd,)
SIM_LOCKED=${SIM_LOCKED:-$([ "$mode" = cst ] && echo 1 || echo 0)}
export SIM_DRIVES SIM_LOCKED
echo "Simulated drives: $SIM_DRIVES. Bus: $bus. Files: $SIM_DIR"
LD_PRELOAD=$library exec plem-drive run "$SIM_DIR/drive.yaml" --unapproved "${@:3}"

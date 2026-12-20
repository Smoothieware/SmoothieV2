#!/bin/bash
# Stage the job root for library-gcc10.sh.
#   stage-library.sh VENDOR_DIR OUT_DIR
# VENDOR_DIR holds uros-jazzy-src.tar and wh/ from microros/fetch-vendor.sh of
# the parent project (hashes: build-profile.json library.source_archive_sha256
# and wheelhouse.tsv). OUT_DIR must not exist; it goes under marked scratch.
set -euo pipefail
V=${1:?VENDOR_DIR}; O=${2:?OUT_DIR}
S=$(cd "$(dirname "$0")/../../.." && pwd)        # SmoothieV2 root
P=$(cd "$S/../.." && pwd)                         # parent project root
[ ! -e "$O" ] || { echo "{\"type\":\"error\",\"message\":\"$O exists\"}"; exit 2; }
mkdir -p "$O"/{vendor,wh,linktest,microros,tools,Firmware/Hal,ros2}
cp "$S/tools/microros/jobs/library-gcc10.sh" "$O/build-job-gcc10.sh"
cp "$S/tools/microros/jobs/apply_candidates.py" "$S/tools/microros/jobs/verify-toolchain-custody.py" "$O/"
cp "$S/tools/microros/check_sources.py" "$O/"
for f in colcon.meta flags.mk toolchain.cmake requirements.lock wheelhouse.tsv sources.lock.yaml; do cp "$S/microros/$f" "$O/$f"; done
cp "$P/microros/vendor-manifest.tsv" "$O/"
cp -R "$S/microros/patches" "$S/microros/port" "$S/microros/colcon.meta" "$S/microros/native-host.lock.json" "$O/microros/"
cp -R "$S/microros/port" "$O/port"
cp -R "$S/ros2/smoothie_interfaces" "$O/smoothie_interfaces"; cp -R "$S/ros2/smoothie_interfaces" "$O/ros2/"
cp -R "$S/tools/microros" "$O/tools/"
cp -R "$S/Firmware/RTOS" "$O/Firmware/"; cp -R "$S/Firmware/Hal/STM32H7xx_HAL_Driver" "$O/Firmware/Hal/"
cp "$P"/tests/linktest/* "$O/linktest/"
cp "$V/uros-jazzy-src.tar" "$O/vendor/"; cp "$V"/wh/* "$O/wh/"
(cd "$O" && sha256sum vendor/uros-jazzy-src.tar > vendor.sha256)
want=$(python3 -c "import json;print(json.load(open('$S/microros/build-profile.json'))['library']['source_archive_sha256'])")
have=$(cut -d' ' -f1 "$O/vendor.sha256")
[ "$want" = "$have" ] || { echo "{\"type\":\"error\",\"message\":\"source tar $have != $want\"}"; exit 3; }
[ -z "$(find "$O" -type l)" ] || { echo '{"type":"error","message":"symlink in stage"}'; exit 4; }
echo "{\"type\":\"artifact\",\"path\":\"$O\",\"source_archive_sha256\":\"$have\"}"

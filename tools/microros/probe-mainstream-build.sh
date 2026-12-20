#!/bin/sh
# Diagnostic only: build an unchanged source snapshot before selecting the
# common compiler. The dispatcher omits Git metadata, so version-string
# equivalence and feature-disabled parity must be proven separately.
set -eu

if [ "$#" -ne 0 ]; then
    printf '%s\n' '{"type":"error","stage":"mainstream_pilot","message":"unexpected arguments"}'
    exit 2
fi

printf '%s\n' '{"type":"progress","stage":"mainstream_pilot","message":"copying immutable snapshot"}'
mkdir work
cp -a Firmware flashloader tools work/
cd work/Firmware
ARMTOOLS=$(dirname "$(command -v arm-none-eabi-gcc)")
RAKEOPT='-j 16'
export ARMTOOLS RAKEOPT
printf '%s\n' '{"type":"progress","stage":"mainstream_pilot","message":"building Prime target"}'
if rake target=Prime -m -j 16 > ../build.log 2>&1; then
    printf '%s\n' '{"type":"result","stage":"mainstream_pilot","status":"passed"}'
else
    result=$?
    cat ../build.log >&2
    printf '{"type":"error","stage":"mainstream_pilot","exit_code":%s}\n' "$result"
    exit "$result"
fi

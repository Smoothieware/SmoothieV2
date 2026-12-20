#!/bin/bash
# Runs ON ni-vm inside `ni-build arm` (see scripts/build-microros.sh). Builds the
# micro-ROS (ROS 2 Jazzy) static library libmicroros.a for the Cortex-M7 and a
# link test. Everything it needs is in the job snapshot (vendored source tar,
# hash-locked wheelhouse, flags, toolchain file, colcon.meta, link test), and the
# whole build runs without network access (bwrap --unshare-net), so any hidden
# download fails instead of silently changing the result.
#
# Output: ./result/ inside the snapshot root (returned by ni-build).
set -euo pipefail

if [ "${UROS_INNER:-0}" != "1" ]; then
    SRC=$(pwd)
    echo "job: hermetic run, network namespace unshared (bwrap --unshare-net)"
    export UROS_INNER=1
    exec bwrap --unshare-net --dev-bind / / --chdir "$SRC" bash "$SRC/build-job-gcc10.sh"
fi

SRC=$(pwd)
export UROS_EXTRA_INCLUDE="-DCORE_CM7 -DSTM32H745xx -I$SRC/Firmware/RTOS/include -I$SRC/Firmware/Hal/STM32H7xx_HAL_Driver -I$SRC/Firmware/Hal/STM32H7xx_HAL_Driver/cmsis"
W=$HOME/ws                 # random per-run path (contains the job UUID); mapped to /uros in __FILE__
V=$HOME/venv
WH=$SRC/wh
R=$SRC/result
TC=arm-none-eabi-
export LC_ALL=C TZ=UTC PYTHONHASHSEED=0
export SOURCE_DATE_EPOCH=1757894400      # 2025-09-15 00:00:00 UTC, date of micro_ros_stm32cubemx_utils jazzy a5b2127
export TOOLCHAIN_PREFIX=$TC
unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY

test ! -e "$R"; mkdir -p "$R"/{config,linktest,meta}
say() { echo "=== $(date -u +%H:%M:%S) $*"; }

fail_report() {   # print the failing packages' logs so that a failed job is diagnosable from the receipt
    local dir=$1 out=$2
    grep -E '^(Failed|Aborted)' "$out" || true
    for p in $(sed -n 's/^Failed *<<< \([^ ]*\).*/\1/p' "$out"); do
        echo "----- $dir/log/latest_build/$p/stdout_stderr.log (tail 80) -----"
        tail -n 80 "$dir/log/latest_build/$p/stdout_stderr.log" || true
        echo "----- $dir/log/latest_build/$p/stderr.log (tail 40) -----"
        tail -n 40 "$dir/log/latest_build/$p/stderr.log" || true
    done
}

say "native host fingerprint check"
PYTHONDONTWRITEBYTECODE=1 python3 "$SRC/tools/microros/check_native_host.py" --lock "$SRC/microros/native-host.lock.json"

say "toolchain check"
BANNER=$(${TC}gcc --version | head -1)
WANT='arm-none-eabi-gcc (GNU Arm Embedded Toolchain 10.3-2021.10) 10.3.1 20210824 (release)'
echo "$BANNER"
[ "$BANNER" = "$WANT" ] || { echo "TOOLCHAIN MISMATCH: wanted '$WANT'"; exit 20; }
export UROS_ABI_FLAGS=$(make -s -f flags.mk print_abi_flags)
export UROS_LIB_OPT=$(make -s -f flags.mk print_opt | cut -d' ' -f1)
export UROS_LIB_DEFS=$(make -s -f flags.mk print_opt | cut -d' ' -f2-)
export UROS_PREFIX_MAP=$(make -s -f flags.mk print_prefix_map | sed "s|@WORK@|$W|")
{
  echo "gcc: $BANNER"; ${TC}ld --version | head -1; ${TC}ar --version | head -1; python3 --version
  echo "UROS_ABI_FLAGS=$UROS_ABI_FLAGS"; echo "UROS_LIB_OPT=$UROS_LIB_OPT"; echo "UROS_LIB_DEFS=$UROS_LIB_DEFS"
  echo "UROS_PREFIX_MAP=$UROS_PREFIX_MAP"; echo "SOURCE_DATE_EPOCH=$SOURCE_DATE_EPOCH"
  echo "HOME(job)=$HOME"
} | tee "$R/meta/env.txt"

say "verify wheelhouse hashes"
awk -F'\t' '!/^#/ && NF>=4 {print $4 "  wh/" $3}' wheelhouse.tsv | sha256sum -c --quiet
test "$(ls wh | wc -l)" = "$(grep -vc '^#' wheelhouse.tsv)"
say "verify source tar hash"
sha256sum -c vendor.sha256

say "venv from wheelhouse"
python3 -m venv --without-pip "$V"
"$V/bin/python" "$(ls $WH/pip-*.whl)/pip" install --no-index --no-deps --quiet "$(ls $WH/pip-*.whl)"
grep -v '^empy==' requirements.lock | grep -v '^#' > "$HOME/req-nowheel-empy.txt"
"$V/bin/python" -m pip install --no-index --no-deps --require-hashes --find-links "$WH" --quiet -r "$HOME/req-nowheel-empy.txt"
"$V/bin/python" -m pip install --no-index --no-deps --no-build-isolation --quiet "$WH/empy-3.3.4.tar.gz"
export PATH=$V/bin:$PATH
"$V/bin/python" -m pip freeze > "$R/meta/pip-freeze.txt"
cmake --version | head -1 | tee "$R/meta/cmake-version.txt"
test "$(cmake --version | head -1)" = "cmake version 3.31.10"

say "unpack vendored sources"
mkdir -p "$W"; tar -xf vendor/uros-jazzy-src.tar -C "$W"; cd "$W"
PYTHONDONTWRITEBYTECODE=1 python3 "$SRC/apply_candidates.py"
mkdir -p mcu_ws/extra_packages
# library_generation.sh: "Workaround: Copy just tf2_msgs" and extra_packages
cp -R mcu_ws/ros2/tf2_msgs_geometry2/tf2_msgs mcu_ws/ros2/tf2_msgs; rm -rf mcu_ws/ros2/tf2_msgs_geometry2
mv mcu_ws/extra/control_msgs mcu_ws/extra_packages/control_msgs; rmdir mcu_ws/extra
cp -R "$SRC/smoothie_interfaces" mcu_ws/extra_packages/smoothie_interfaces
# create.sh ignore list (jazzy) + extra ignores; each only when the directory exists
for p in ros2/rcl_logging/rcl_logging_spdlog ros2/rcl ros2/rosidl/rosidl_typesupport_introspection_cpp ros2/rcpputils \
         ros2/ros2_tracing/test_tracetools uros/rcl/rcl_yaml_param_parser uros/rclc/rclc_examples ros2/ros2_tracing/lttngpy \
         ros2/rmw/rmw_security_common ros2/libyaml_vendor; do
    if [ -d "mcu_ws/$p" ]; then touch "mcu_ws/$p/COLCON_IGNORE"; echo "ignore mcu_ws/$p"; else echo "absent (not ignored): mcu_ws/$p"; fi
done
for p in ament/uncrustify_vendor ros2/ament_cmake_ros/rmw_test_fixture ros2/ament_cmake_ros/rmw_test_fixture_implementation; do
    if [ -d "dev_ws/$p" ]; then touch "dev_ws/$p/COLCON_IGNORE"; echo "ignore dev_ws/$p"; else echo "absent (not ignored): dev_ws/$p"; fi
done
PYTHONDONTWRITEBYTECODE=1 python3 "$SRC/tools/microros/configure_library.py" --source-root "$SRC" --output "$W/mcu_ws/colcon.meta"

say "dev_ws build (host tools: ament, no cross compile)"
cd "$W/dev_ws"
rc=0; colcon build > "$HOME/dev_ws.out" 2>&1 || rc=$?
tail -n 8 "$HOME/dev_ws.out"
[ $rc = 0 ] || { fail_report "$W/dev_ws" "$HOME/dev_ws.out"; exit 21; }
set +u; . install/setup.bash; set -u

say "mcu_ws build (cross compile, Cortex-M7)"
cd "$W/mcu_ws"
rc=0
colcon build --merge-install --packages-ignore-regex='.*_cpp' --metas "$W/mcu_ws/colcon.meta" \
  --cmake-args "--no-warn-unused-cli" -DCMAKE_POSITION_INDEPENDENT_CODE:BOOL=OFF -DTHIRDPARTY=ON \
  -DBUILD_SHARED_LIBS=OFF -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
  -DROSIDL_GENERATOR_C_DISABLE_TYPE_DESCRIPTION_CODEGEN=ON \
  -DCMAKE_TOOLCHAIN_FILE="$SRC/toolchain.cmake" -DCMAKE_VERBOSE_MAKEFILE=ON > "$HOME/mcu_ws.out" 2>&1 || rc=$?
tail -n 12 "$HOME/mcu_ws.out"
[ $rc = 0 ] || { fail_report "$W/mcu_ws" "$HOME/mcu_ws.out"; exit 22; }

test -f "$W/mcu_ws/install/include/smoothie_interfaces/smoothie_interfaces/msg/command_header.h"
say "package libmicroros.a"
L=$W/lib; rm -rf "$L"; mkdir -p "$L/x"; cd "$L/x"
: > "$R/meta/members-per-lib.txt"; : > "$R/meta/duplicate-members.txt"
total_in=0
for f in $(find "$W/mcu_ws/install/lib" -name '*.a' | sort); do
    base=$(basename "$f" .a)
    n=$(${TC}ar t "$f" | wc -l); total_in=$((total_in + n))
    # An archive can hold several members with the same name (objects of the same file name in different
    # source directories); a plain `ar x` keeps only the last one. Extract every instance with `ar xN`
    # and name the 2nd, 3rd, ... instance "<lib>-<n>~<member>".
    mkdir "t_$base"
    ${TC}ar t "$f" | awk '{c[$0]++; print c[$0] "\t" $0}' | while IFS=$'\t' read -r idx m; do
        (cd "t_$base"; ${TC}ar xN "$idx" "$f" "$m")
        if [ "$idx" = 1 ]; then dst="$base-$m"; else dst="$base-$idx~$m"; echo "duplicate member: $base $m instance $idx" >> "$R/meta/duplicate-members.txt"; fi
        mv -- "t_$base/$m" "$dst"
    done
    rmdir "t_$base"
    printf '%s\t%s\t%s\n' "$base" "$n" "$(stat -c %s "$f")" >> "$R/meta/members-per-lib.txt"
done
n_out=$(ls | wc -l)
echo "members in input archives: $total_in; files after extraction: $n_out" | tee "$R/meta/member-count.txt"
[ "$total_in" = "$n_out" ] || { echo "MEMBER NAME COLLISION: $((total_in - n_out)) members lost"; exit 23; }
ls | sort > ../members.list
${TC}ar rcD ../libmicroros.a $(cat ../members.list)
${TC}ranlib -D ../libmicroros.a
sha256sum $(cat ../members.list) > "$R/meta/members.sha256"
cd "$L"
cp libmicroros.a "$R/libmicroros.a"
sha256sum "$R/libmicroros.a" | sed "s|$R/||" | tee "$R/meta/archive.sha256"
ls -l libmicroros.a | tee "$R/meta/archive-size.txt"
${TC}readelf -A libmicroros.a 2>/dev/null | grep -E "Tag_CPU_name|Tag_CPU_arch:|Tag_FP_arch|Tag_ABI_VFP_args|Tag_ABI_enum_size|Tag_THUMB_ISA_use" | sort | uniq -c | tee "$R/meta/eabi-attributes.txt"

say "headers, extra files"
cd "$W/mcu_ws"
cp -R install/include "$L/include"
find "$L/include" -type f -not -name '*.h' -not -name '*.hpp' -delete
find "$L/include" -type d -empty -delete
for pkg in $(colcon list --names-only); do
    if [ -d "$L/include/$pkg/$pkg" ]; then
        cp -a "$L/include/$pkg/$pkg/." "$L/include/$pkg/"; rm -rf "$L/include/$pkg/$pkg"
    fi
done
cp -R "$L/include" "$R/include"
find "$R/include" -type f | wc -l | tee "$R/meta/header-count.txt"
{ find ros2 \( -name '*.srv' -o -name '*.msg' -o -name '*.action' \) | awk -F/ '{print $(NF-2)"/"$NF}'
  find extra_packages \( -name '*.srv' -o -name '*.msg' -o -name '*.action' \) | awk -F/ '{print $(NF-2)"/"$NF}'; } | sort > "$R/available_ros2_types"
awk -F'\t' '!/^#/ && NF>=5 {print $3, $5}' "$SRC/vendor-manifest.tsv" | sort > "$R/built_packages"
# generated configuration headers: proof of which options took effect
for c in $(find install/include -name 'config.h' | sort); do cp "$c" "$R/config/$(echo "$c" | sed 's|install/include/||; s|/|__|g')"; done
ls "$R/config"
# effective compile lines (from the verbose make logs), one per package family
: > "$R/meta/compile-lines.txt"
for p in rcutils rmw_microxrcedds microxrcedds_client microcdr rclc rcl std_msgs; do
    f=$W/mcu_ws/log/latest_build/$p/stdout_stderr.log
    [ -f "$f" ] && { echo "## $p"; grep -m1 -E "arm-none-eabi-gcc .* -c " "$f" | sed "s|$W|\$W|g"; } >> "$R/meta/compile-lines.txt"
done
cat "$R/meta/compile-lines.txt"
# the LAST -O option of every compile line is the effective one: it must be the requested library level
want_opt=$(make -s -f "$SRC/flags.mk" print_opt | cut -d' ' -f1)
grep -v '^##' "$R/meta/compile-lines.txt" | while read -r line; do
    eff=$(echo "$line" | grep -o -E ' -O[0-9sgz]( |$)' | tail -1 | tr -d ' ')
    [ "$eff" = "$want_opt" ] || { echo "EFFECTIVE OPTIMISATION $eff differs from requested $want_opt"; exit 24; }
done
echo "effective optimisation level of all sampled compile lines: $want_opt"
cp "$W/mcu_ws/colcon.meta" "$R/meta/colcon.meta"

say "capture configuration and host tool evidence"
(cd "$W"; find dev_ws/build mcu_ws/build -name CMakeCache.txt -type f -print0 | tar --null -T - -czf "$R/meta/cmake-caches.tgz")
(cd "$W/dev_ws"; colcon list > "$R/meta/dev-discovered-packages.txt")
(cd "$W/mcu_ws"; colcon list > "$R/meta/mcu-discovered-packages.txt")
for tool in cmake make gcc g++ python3; do
  command -v "$tool" || continue
  toolpath=$(command -v "$tool"); printf '%s\t%s\t' "$tool" "$toolpath" >> "$R/meta/host-tools.txt"
  sha256sum "$toolpath" >> "$R/meta/host-tools.txt"
done
say "reproducibility diagnostics"
{
 echo "work dir (W): $W"; echo "job dir (HOME): $HOME"
 echo "occurrences of W in strings of the archive: $(${TC}strings -a "$L/libmicroros.a" | grep -c -F "$W" || true)"
 echo "occurrences of HOME in strings of the archive: $(${TC}strings -a "$L/libmicroros.a" | grep -c -F "$HOME" || true)"
 echo "occurrences of the job uuid in strings of the archive: $(${TC}strings -a "$L/libmicroros.a" | grep -c -F "$(basename "$HOME")" || true)"
 echo "month-day-year date strings (__DATE__ style): $(${TC}strings -a "$L/libmicroros.a" | grep -c -E '(Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec) [ 0-9][0-9] 20[0-9][0-9]' || true)"
 echo "samples of /uros/ mapped paths: $(${TC}strings -a "$L/libmicroros.a" | grep -c '^/uros/' || true)"
 echo "first 5 ar members (mtime/uid/gid columns):"; ${TC}ar tv "$L/libmicroros.a" | sed -n 1,5p
} | tee "$R/meta/repro-strings.txt"

say "link test"
cd "$SRC/linktest"
CF="$UROS_ABI_FLAGS $UROS_LIB_OPT $UROS_LIB_DEFS -std=c11 -Wall -Wextra"
LD="$UROS_ABI_FLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-T,placeholder.ld"
${TC}gcc $CF -I"$R/include" -c main.c -o main.o
${TC}gcc $CF -I"$R/include" -c stubs.c -o stubs.o
${TC}gcc $LD -Wl,-Map,"$R/linktest/app.map" main.o stubs.o -Wl,--start-group "$L/libmicroros.a" -lc -lm -lnosys -lgcc -Wl,--end-group -o "$R/linktest/app.elf"
${TC}gcc $CF -c baseline_main.c -o bmain.o
${TC}gcc $CF -c baseline_stubs.c -o bstubs.o
${TC}gcc $LD -Wl,-Map,"$R/linktest/baseline.map" bmain.o bstubs.o -o "$R/linktest/baseline.elf"
${TC}readelf -A "$R/linktest/app.elf" | grep -E "Tag_CPU_name|Tag_FP_arch|Tag_ABI_VFP_args" | tee "$R/linktest/app-eabi.txt"
# which archive members the linker pulled in (from the map file), largest groups
rm -f "$R/linktest/app.elf.unused"

say "logs"
tar -C "$W" -czf "$R/logs.tgz" dev_ws/log mcu_ws/log 2>/dev/null || true
cp "$HOME/mcu_ws.out" "$R/meta/mcu_ws.out"; cp "$HOME/dev_ws.out" "$R/meta/dev_ws.out"
say "done"

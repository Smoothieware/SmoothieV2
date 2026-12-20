#!/bin/bash
set -eu
export SOURCE_DATE_EPOCH=1704067200 GIT_CONFIG_NOSYSTEM=1
export ARMTOOLS="$(dirname "$(command -v arm-none-eabi-gcc)")"
mkdir result "$HOME/uros-lib"; tar -xf lib.tar -C "$HOME/uros-lib"
src="$HOME/src"
fresh() { rm -rf -- "$src"; mkdir "$src"; tar -xf fork.tar -C "$src"; tar -xf gitmeta.tar -C "$src"; }
for config in default debug; do
  fresh; flags=""; [ "$config" = debug ] && flags="debug=1"
  printf '{"type":"progress","stage":"contracts-%s"}\n' "$config"
  if ! (cd "$src/Firmware" && MICROROS=1 MICROROS_LIB="$HOME/uros-lib" rake target=Prime testing=1 test=microros_contracts,microros_startup,microros_session $flags -m -j16) > "result/contracts-$config.log" 2>&1; then
    { grep -E -A4 "error:|undefined reference" "result/contracts-$config.log" | head -80; tail -30 "result/contracts-$config.log"; } >&2; exit 1; fi
  # main.cpp is not part of a test image: compile it alone with the hooks enabled.
  if ! (cd "$src/Firmware" && MICROROS=1 MICROROS_LIB="$HOME/uros-lib" rake target=Prime testing=1 test=microros_contracts $flags smoothiev2_Prime/src/main.o) > "result/main-hooks-$config.log" 2>&1; then
    { grep -E -A4 "error:|undefined reference" "result/main-hooks-$config.log" | head -80; tail -30 "result/main-hooks-$config.log"; } >&2; exit 1; fi
  out="$src/Firmware/smoothiev2_Prime"
  cp "$out/smoothiev2.map" "result/contracts-$config.map"
  arm-none-eabi-size -A "$out/smoothiev2.elf" > "result/contracts-$config.size"
  arm-none-eabi-nm -A --defined-only "$out/smoothiev2.elf" > "result/contracts-$config.symbols"
  grep -c 'warning:' "result/contracts-$config.log" > "result/contracts-$config.warnings" || true
  # Link-spike measurements: flash region length, image regions, the ROS
  # arena's RAM placement and any 64-bit atomic helper (none may be linked).
  grep 'LENGTH =' "$src/Firmware/STM32H745_FLASH.ld" > "result/contracts-$config.memory"
  arm-none-eabi-size "$out/smoothiev2.elf" > "result/contracts-$config.berkeley"
  arm-none-eabi-nm -S --defined-only "$out/smoothiev2.elf" | grep -E 'arenaE|RosMemory|5arena' > "result/contracts-$config.arena" || true
  # 64-bit atomic audit (T04): each helper, the archive member that supplied
  # it (map "included to satisfy reference" lines) and every calling function.
  { grep -E '__atomic_[a-z_]+_8$' "result/contracts-$config.symbols" || true
    grep -B1 -E '\(__atomic_[a-z_]+_8\)' "$out/smoothiev2.map" || true
    arm-none-eabi-objdump -d "$out/smoothiev2.elf" | awk '/^[0-9a-f]+ <.*>:$/ {fn=$2} /bl?\s+[0-9a-f]+ <__atomic_[a-z_]+_8>/ {print fn, $NF}' | sort | uniq -c
  } > "result/contracts-$config.atomic64"
  # The real MICROROS=1 firmware image (ROS task, board stack, main.cpp hooks).
  printf '{"type":"progress","stage":"firmware-%s"}\n' "$config"
  fw="$HOME/firmware-$config"; rm -rf -- "$fw"; mkdir "$fw"
  tar -xf fork.tar -C "$fw"; tar -xf gitmeta.tar -C "$fw"
  if ! (cd "$fw/Firmware" && MICROROS=1 MICROROS_LIB="$HOME/uros-lib" rake target=Prime $flags -m -j16) > "result/firmware-$config.log" 2>&1; then
    tail -60 "result/firmware-$config.log" >&2; exit 1; fi
  fwout="$fw/Firmware/smoothiev2_Prime"
  cp "$fwout/smoothiev2.map" "result/firmware-$config.map"
  # The flashable image (MD5 appended by the Rakefile) and its ELF, for the board test.
  cp "$fwout/smoothiev2.bin" "result/firmware-$config.bin"; cp "$fwout/smoothiev2.elf" "result/firmware-$config.elf"
  # RAM gate: no generated type metadata in RAM (check_ram_map.py).
  if ! python3 "$fw/tools/microros/check_ram_map.py" --max-bytes 137000 --max-region axi=78000 --max-region dtcm=26800 --max-region sram_1=31600 --max-group lib_data=64 --max-group lib_bss=42000 --max-group job_tables=6400 "result/firmware-$config.map" > "result/firmware-$config.ram-map.json"; then
    cat "result/firmware-$config.ram-map.json" >&2; exit 1; fi
  arm-none-eabi-size "$fwout/smoothiev2.elf" > "result/firmware-$config.berkeley"
  arm-none-eabi-size -A "$fwout/smoothiev2.elf" > "result/firmware-$config.size"
  grep -c 'warning:' "result/firmware-$config.log" > "result/firmware-$config.warnings" || true
  if grep 'warning:' "result/firmware-$config.log" | grep -v 'heap_useNewlib.c:60' | grep -q .; then
    grep 'warning:' "result/firmware-$config.log" | grep -v 'heap_useNewlib.c:60' | sort -u | head -20 >&2
    printf '%s\n' "{\"type\":\"error\",\"message\":\"firmware-$config has warnings beyond mainstream heap_useNewlib.c:60\"}"; exit 1; fi
  arm-none-eabi-nm -S --size-sort --defined-only "$fwout/smoothiev2.elf" | grep -E 'reply_buffer|5arena|RosBoardStack|ROSThread' > "result/firmware-$config.ros-ram" || true
  { arm-none-eabi-nm --defined-only "$fwout/smoothiev2.elf" | grep -E '__atomic_[a-z_]+_8$' || true
    arm-none-eabi-objdump -d "$fwout/smoothiev2.elf" | awk '/^[0-9a-f]+ <.*>:$/ {fn=$2} /bl?\s+[0-9a-f]+ <__atomic_[a-z_]+_8>/ {print fn, $NF}' | sort | uniq -c
  } > "result/firmware-$config.atomic64"
  rm -rf -- "$fw"
done
contracts_src="$src"
for name in mainstream fork; do
  # A fresh folder per build: removing the previous build tree raced with its
  # last writer once (job be1e417c682447cda0fa19faab23801a).
  src="$HOME/all-tests-$name"; mkdir "$src"; tar -xf "$name.tar" -C "$src"; tar -xf gitmeta.tar -C "$src"
  printf '{"type":"progress","stage":"all-tests-%s"}\n' "$name"
  if (cd "$src/Firmware" && rake target=Prime testing=1 -m -j16) > "result/all-tests-$name.log" 2>&1; then echo passed > "result/all-tests-$name.status"; else echo failed > "result/all-tests-$name.status"; fi
  # rake -m can exit on the first failure while compilers still write the log.
  for _ in $(seq 600); do pgrep -f -- "$src/" >/dev/null || break; sleep 1; done
  if pgrep -f -- "$src/" >/dev/null; then echo "all-tests compilers still running: $name" >&2; exit 44; fi
  grep -E "error:|undefined reference|Error " "result/all-tests-$name.log" | sed "s#$src/##" | sort -u > "result/all-tests-$name.errors" || true
done
if grep -qE '(Compiling|-c -o) [^ ]*(utils/microros/|TEST_microros)' result/all-tests-fork.log; then echo "micro-ROS source in ordinary test build" >&2; exit 43; fi
cmp result/all-tests-mainstream.status result/all-tests-fork.status
diff result/all-tests-mainstream.errors result/all-tests-fork.errors
printf '{"type":"observation","all_tests":"%s","errors":%s}\n' "$(cat result/all-tests-fork.status)" "$(wc -l < result/all-tests-fork.errors)"
rm -rf -- "$contracts_src" "$HOME/all-tests-mainstream" "$HOME/all-tests-fork" "$HOME/uros-lib" || true
printf '%s\n' '{"type":"result","status":"passed","message":"MICROROS=1 contracts, startup and session test units linked, main.cpp hooks compiled and MICROROS=1 firmware linked (default and debug); all-tests build without micro-ROS identical in outcome and errors to mainstream"}'

#!/bin/bash
# T02 feature-disabled parity: fork (MICROROS unset) vs mainstream e9eef522
# with only the enumerated bug fixes (newlib heap, module registry, flash loader flash.c, SD_read cache-line alignment), plus plain mainstream for the
# recorded difference. Same extraction path, epoch and git metadata for all.
set -eu
export SOURCE_DATE_EPOCH=1704067200 GIT_CONFIG_NOSYSTEM=1
export ARMTOOLS="$(dirname "$(command -v arm-none-eabi-gcc)")"
unset MICROROS || true
mkdir result
src="$HOME/parity-src"
for config in default debug; do
  for name in mainstream mainstream-fixes fork; do
    mkdir "$src"
    tar -xf "$name.tar" -C "$src"
    tar -xf gitmeta.tar -C "$src"
    flags=""; [ "$config" = debug ] && flags="debug=1"
    printf '{"type":"progress","stage":"%s-%s","message":"building Prime"}\n' "$name" "$config"
    if ! (cd "$src/Firmware" && rake target=Prime $flags -m -j16) > "result/$name-$config.log" 2>&1; then
      tail -50 "result/$name-$config.log" >&2; exit 1
    fi
    out="$src/Firmware/smoothiev2_Prime"
    arm-none-eabi-size -A "$out/smoothiev2.elf" > "result/$name-$config.size"
    arm-none-eabi-size "$out/smoothiev2.elf" > "result/$name-$config.berkeley"
    arm-none-eabi-nm --defined-only "$out/smoothiev2.elf" | awk '{print $NF}' | sort > "result/$name-$config.symbols"
    # Fully sorted: nm -n leaves symbols at one address in symbol-table order.
    arm-none-eabi-nm --defined-only "$out/smoothiev2.elf" | LC_ALL=C sort > "result/$name-$config.addresses"
    sha256sum "$out/smoothiev2.bin" "$out/flashloader.bin" | sed "s#$out/##" > "result/$name-$config.sha256"
    mkdir -p "$HOME/built/$name-$config"; cp "$out/smoothiev2.bin" "$out/flashloader.bin" "$HOME/built/$name-$config/"
    rm -rf -- "$src"
  done
  if grep -E '^(rcl_|rclc_|rmw_|uxr_|vUdpCloseRequest|xUdpReceiveQueueHasCapacity)' "result/fork-$config.symbols"; then
    echo "ROS or ROS-lifecycle symbols present in feature-disabled $config build" >&2; exit 42
  fi
  if [ "$config" = default ]; then
    for image in smoothiev2.bin flashloader.bin; do
      cmp "$HOME/built/mainstream-fixes-$config/$image" "$HOME/built/fork-$config/$image"
    done
    printf '{"type":"progress","stage":"%s","message":"fork equals mainstream+bugfixes byte for byte"}\n' "$config"
  else
    # Debug images carry recorded differences (__LINE__ immediates shifted by
    # ROS-only #ifdef blocks in the network sources, and the trailing MD5).
    # Every symbol must still have the same address and the sizes must match;
    # the differing byte offsets are kept for comparison with the record.
    diff "result/mainstream-fixes-$config.addresses" "result/fork-$config.addresses" | head -20 >&2 || true
    cmp "result/mainstream-fixes-$config.addresses" "result/fork-$config.addresses"
    cmp "result/mainstream-fixes-$config.berkeley" "result/fork-$config.berkeley" || \
      diff <(awk 'NR>1{print $1,$2,$3}' "result/mainstream-fixes-$config.berkeley") <(awk 'NR>1{print $1,$2,$3}' "result/fork-$config.berkeley")
    cmp "$HOME/built/mainstream-fixes-$config/flashloader.bin" "$HOME/built/fork-$config/flashloader.bin"
    cmp -l "$HOME/built/mainstream-fixes-$config/smoothiev2.bin" "$HOME/built/fork-$config/smoothiev2.bin" > "result/debug-cmp.txt" || true
    # Recorded 1-based offsets of the __LINE__ immediates (Network::network_thread,
    # FreeRTOS_IPInit, prvProcessEthernetPacket); the last 32 bytes are the
    # hex MD5 the Rakefile appends. Any other differing byte fails.
    recorded=" 442513 442514 442515 442516 704729 704730 704731 704732 704749 704767 704801 705797 "
    size=$(stat -c %s "$HOME/built/fork-$config/smoothiev2.bin")
    unexpected=$(awk -v size="$size" -v recorded="$recorded" '$1 <= size - 32 && index(recorded, " " $1 " ") == 0 {print $1}' result/debug-cmp.txt)
    if [ -n "$unexpected" ]; then echo "unrecorded debug byte differences at: $(echo $unexpected | head -c 400)" >&2; exit 44; fi
    printf '{"type":"observation","config":"%s","symbols_same_addresses":true,"only_recorded_offsets":true,"differing_bytes":%s}\n' "$config" "$(wc -l < result/debug-cmp.txt)"
  fi
  if cmp -s "$HOME/built/mainstream-$config/smoothiev2.bin" "$HOME/built/fork-$config/smoothiev2.bin"; then same=true; else same=false; fi
  printf '{"type":"observation","config":"%s","fork_equals_plain_mainstream":%s}\n' "$config" "$same"
  diff "result/mainstream-$config.symbols" "result/fork-$config.symbols" > "result/symbols-$config.diff" || true
done
rm -rf -- "$HOME/built"
printf '%s\n' '{"type":"result","status":"passed","message":"Feature-disabled fork images equal mainstream e9eef522 plus the enumerated bug fixes at -O2; debug images have identical symbol addresses; no ROS symbols."}'

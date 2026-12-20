#!/bin/bash
# Middleware input reservation: build the real rmw callbacks/types/memory
# sources against the locked headers, once unpatched (base) and once patched
# (new); run the reserve test on each. Expected: base fails, new passes.
set -u
mkdir -p result lib cdr && tar xf lib.tar -C lib && tar xf cdr.tar -C cdr
for v in base new; do
  mkdir -p "$v" && tar xf "$v.tar" -C "$v"
  S="$v/rmw_microxrcedds_c/src"
  if cc -std=gnu11 -Wall -I lib/include -I "$S" test.c "$S/types.c" "$S/memory.c" "$S/callbacks.c" cdr/src/c/common.c cdr/src/c/types/*.c \
       -no-pie -Wl,--unresolved-symbols=ignore-all -o "t-$v" > "result/$v-build.txt" 2>&1; then
    "./t-$v" > "result/$v.txt" 2>&1; echo $? > "result/$v.status"
  else
    echo build-failed > "result/$v.status"
  fi
  echo "{\"type\":\"result\",\"variant\":\"$v\",\"status\":\"$(cat result/$v.status)\"}"
done

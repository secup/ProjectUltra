#!/bin/bash
# Builds render_bound and ofdm_fer for the S4b re-time (#276): the commit is unpacked by git archive
# into ~/v2-render-s4b/tree beforehand. Release, one tool after another, make -j3.
set -u
R=~/v2-render-s4b
cmake -S "$R/tree" -B "$R/tree/build-rel" -DCMAKE_BUILD_TYPE=Release > "$R/cfg.log" 2>&1 || {
  echo "cfg FAIL"; exit 1; }
for tool in render_bound ofdm_fer; do
  nice make -C "$R/tree/build-rel" -j3 "$tool" > "$R/build_$tool.log" 2>&1 && echo "built $tool" ||
    { echo "build FAIL $tool"; exit 1; }
  md5sum "$R/tree/build-rel/tools/$tool"
done
echo BUILD_DONE

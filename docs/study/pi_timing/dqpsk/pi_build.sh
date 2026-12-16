#!/bin/bash
# Builds robust_fer for the tree (6ec79d2f) and its two scratch variants, one after another.
set -u
R=~/v2-timing-spread/dpsk
for src in $R/tree $R/variants/onepass $R/variants/timers; do
  cmake -S $src -B $src/build-rel -DCMAKE_BUILD_TYPE=Release > $src/cfg.log 2>&1 || { echo "cfg FAIL $src"; continue; }
  nice make -C $src/build-rel -j3 robust_fer > $src/build.log 2>&1 && echo "built $src" || echo "build FAIL $src"
  md5sum $src/build-rel/tools/robust_fer 2>/dev/null
done
echo BUILD_ALL_DONE

#!/usr/bin/env bash
# Build ./sim inside the pixi environment. NLOPT=<prefix> also builds the team's NMPC arm.
set -euo pipefail
cd "$(dirname "$0")"; mkdir -p .deps; P=../../src/nav_planner
[[ -d .deps/GCOPTER ]] || { git clone -q https://github.com/ZJU-FAST-Lab/GCOPTER.git .deps/GCOPTER; git -C .deps/GCOPTER checkout -q e0444f6d47b84f972ced91746b05feb36ce1fd4f; }
# The same Navigator, with its lookahead as a variable so that it can be swept.
sed 's/^constexpr double kLookahead = 0.3;.*/double kLookahead = 0.3;/; s/^}  \/\/ namespace$/}\nvoid setLookahead(double v) { kLookahead = v; }/' $P/src/navigator.cpp > .deps/navigator.cpp
grep -q '^double kLookahead' .deps/navigator.cpp && grep -q setLookahead .deps/navigator.cpp
extra=()
if [[ -n "${NLOPT:-}" ]]; then
  [[ -d .deps/control ]] || git clone -q --depth 1 -b components/control/feature/omni-nmpc https://github.com/trident-rm/trident-nav-2027.git .deps/control
  extra=(-DWITH_NMPC -I.deps/control/nav_omni_nmpc/include .deps/control/nav_omni_nmpc/src/nmpc.cpp -I"$NLOPT/include" -L"$NLOPT/lib" -lnlopt -Wl,-rpath,"$NLOPT/lib")
fi
"${CXX:-c++}" -std=c++17 -O2 -DNDEBUG -w -I$P/include -I.deps/GCOPTER/gcopter/include -I"$CONDA_PREFIX/include/eigen3" \
  sim.cpp $P/src/{grid,dstar_lite,velocity_pid}.cpp .deps/navigator.cpp ${extra[@]+"${extra[@]}"} -o sim

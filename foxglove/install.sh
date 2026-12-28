#!/usr/bin/env bash
# Build foxglove_bridge 3.7.1. Before 3.7.0 the bridge ignores client_topic_whitelist, and pixi has
# 3.6.x. Delete this script once pixi has 3.7.0 or newer.
#   pixi run bash foxglove/install.sh
#   source foxglove/.bridge/install/local_setup.bash    (inside `pixi shell` or `pixi run`)
set -euo pipefail

commit=3582945608fe078c2b209f7f4076d65c43f818e5   # ros-v3.7.1
url=https://github.com/foxglove/foxglove-sdk
dir="$(cd "$(dirname "$0")" && pwd)/.bridge"

if [[ -z "${CONDA_PREFIX:-}" || -z "${AMENT_PREFIX_PATH:-}" ]]; then
  echo "Run this through pixi: pixi run bash foxglove/install.sh" >&2
  exit 1
fi

[[ -d "$dir/src/.git" ]] || git init -q "$dir/src"
git -C "$dir/src" sparse-checkout set ros
git -C "$dir/src" fetch -q --depth 1 --filter=blob:none "$url.git" "$commit"
git -C "$dir/src" checkout -q --detach "$commit"

args=(-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DFOXGLOVE_BRIDGE_REMOTE_ACCESS=OFF
      "-DPython3_EXECUTABLE=$CONDA_PREFIX/bin/python")
if [[ "$(uname)" == Darwin ]]; then
  # On Linux the build fetches the SDK itself. On a Mac it has to be given one, and one source file
  # misses an include.
  zip="$dir/sdk.zip"
  curl -fsSL -o "$zip" "$url/releases/download/sdk%2Fv0.33.0/foxglove-v0.33.0-cpp-aarch64-apple-darwin.zip"
  echo "60ebff904049dc6c16d8935981ee116f490e1c7d193e5c8bba43065f17e5caea  $zip" | shasum -a 256 -c - >/dev/null
  unzip -qo "$zip" -d "$dir/sdk"
  args+=("-DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_SDK=$dir/sdk/foxglove"
         "-DCMAKE_CXX_FLAGS=${CXXFLAGS:-} -include map")
  LDFLAGS="${LDFLAGS:-} -framework IOKit -framework CoreFoundation -framework Security"
fi

# pixi's own bridge library is found first otherwise, and the old bridge runs under the new name.
export LDFLAGS="-Wl,-rpath,$dir/install/foxglove_bridge/lib ${LDFLAGS:-}"

cd "$dir"
rm -rf build install
colcon build --base-paths src/ros/src/foxglove_bridge --cmake-args "${args[@]}"

# The version comes from the library that really loads. An old one would let clients publish /cmd_vel.
log="$dir/version.log"
"$dir/install/foxglove_bridge/lib/foxglove_bridge/foxglove_bridge" \
  --ros-args -p port:=0 -p address:=127.0.0.1 >"$log" 2>&1 &
sleep 3
kill $!
wait || true
if ! grep -q 'Starting foxglove_bridge (.*3\.7\.1' "$log"; then
  echo "The bridge that runs is not 3.7.1:" >&2
  cat "$log" >&2
  rm -rf install
  exit 1
fi
echo "foxglove_bridge 3.7.1 is in $dir/install"

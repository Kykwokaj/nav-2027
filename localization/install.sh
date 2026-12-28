#!/usr/bin/env bash
# Build TriLIO's ROS node at a pinned commit. From the repo root:
#   pixi run bash localization/install.sh
#   source localization/.trilio/install/setup.bash    (inside `pixi shell` or `pixi run`)
set -euo pipefail

commit=e0bf40d88c6206113bf87a511421310c687ca3ba
url=https://github.com/trident-rm/trilio.git
dir="$(cd "$(dirname "$0")" && pwd)/.trilio"

if [[ -z "${CONDA_PREFIX:-}" || -z "${AMENT_PREFIX_PATH:-}" ]]; then
  echo "Run this through pixi: pixi run bash localization/install.sh" >&2
  exit 1
fi

[[ -d "$dir/.git" ]] || git init -q "$dir"
if [[ "$(git -C "$dir" rev-parse -q --verify HEAD || true)" != "$commit" ]]; then
  git -C "$dir" fetch -q --depth 1 "$url" "$commit"
  git -C "$dir" checkout -q --detach "$commit"
fi
# The live MID360 sends a zero point for each ray without an echo. TriLIO counts them as lost data, and
# its health then stays Lost. TRILIO_ISSUES.md has the details.
git -C "$dir" checkout -q "$commit" -- crates
git -C "$dir" apply "$dir/../trilio.patch"

# ros.sh writes its Cargo patch file here. TriLIO's own pixi would create it.
mkdir -p "$dir/.pixi"
bash "$dir/scripts/ros.sh" install "$dir/install"

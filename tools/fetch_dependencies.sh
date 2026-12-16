#!/usr/bin/env bash
# Fetch into a staging directory. Refuse to replace local driver modifications.
set -euo pipefail
cd "$(dirname "$0")/.."
for dest in src/hesai src/realsense-ros src/fast_livo/vendor/vikit; do
  if [[ -e "$dest" || -L "$dest" ]]; then
    echo "Already exists: $dest. Use a fresh checkout." >&2
    exit 1
  fi
done
stage=$(mktemp -d .fetch-XXXXXX)
trap 'rm -r -- "$stage"' EXIT
python3 - "$stage" <<'PY'
from pathlib import Path
from subprocess import run
import re
import sys
import yaml

lock = yaml.safe_load(Path('drivers.repos').read_text())['repositories']
for name in ('hesai', 'realsense-ros', 'vikit'):
    entry = lock[name]
    commit = entry['version']
    if entry['type'] != 'git' or not re.fullmatch('[0-9a-f]{40}', commit):
        raise ValueError(f'Expected a pinned Git commit for {name}')
    path = Path(sys.argv[1]) / name
    run(['git', 'init', '-q', path], check=True)
    for args in (['remote', 'add', 'origin', entry['url']],
                 ['fetch', '--depth=1', 'origin', commit],
                 ['checkout', '-q', '--detach', commit]):
        run(['git', '-C', path, *args], check=True)
PY
git -C "$stage/hesai" submodule update --init --recursive --depth 1
git -C "$stage/realsense-ros" apply "$PWD/patches/realsense-ros-lyrical.patch"
vk="$stage/vikit/src/depd/rpg_vikit/vikit_common"
mkdir -p "$stage/camera/include/vikit" "$stage/camera/src"
cp "$vk"/include/vikit/{abstract_camera,aligned_mem,math_utils,pinhole_camera,vision}.h "$stage/camera/include/vikit/"
cp "$vk"/src/{math_utils,pinhole_camera,vision}.cpp "$stage/camera/src/"
mv "$stage/hesai" "$stage/realsense-ros" src/
mv "$stage/camera" src/fast_livo/vendor/vikit

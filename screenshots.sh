#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
export PYTHONPATH="$PWD:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/m4mpl}"
sha256sum -c locked.sha256
bash build.sh
mkdir -p replay/data
for family in multiroom maze_bottleneck_dead_end flight_assisted; do
    python3 replay/collect.py "$family"
done
python3 replay/view.py
echo "Open screenshots/index.html or the six PNGs in screenshots/"

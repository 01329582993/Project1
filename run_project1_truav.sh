#!/usr/bin/env bash
# Launcher for Project1 (UavNetSim) with TRUAV integration
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKGS="/home/bello/.local/truav_pkgs"

export PYTHONPATH="$SCRIPT_DIR:$PKGS/usr/lib/python3/dist-packages:/usr/lib/python3/dist-packages"
export LD_LIBRARY_PATH="$PKGS/usr/lib/x86_64-linux-gnu:$PKGS/usr/lib/x86_64-linux-gnu/blas:$PKGS/usr/lib/x86_64-linux-gnu/lapack"
export MATPLOTLIBRC="$PKGS/usr/share/matplotlib/mpl-data"
export MPLCONFIGDIR="/tmp/mplconfig"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
mkdir -p "$MPLCONFIGDIR"

python3 "$SCRIPT_DIR/main.py" "$@"

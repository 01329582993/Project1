#!/usr/bin/env bash
# Portable launcher for Project1 (UavNetSim) with TRUAV integration
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ -n "${PYTHONPATH:-}" ]]; then
    export PYTHONPATH="$SCRIPT_DIR:$PYTHONPATH"
else
    export PYTHONPATH="$SCRIPT_DIR"
fi

# Optional local package cache (used only if present on host)
DEFAULT_PKGS="${TRUAV_PKGS_DIR:-$HOME/.local/truav_pkgs}"
if [[ -d "$DEFAULT_PKGS" ]]; then
    export PYTHONPATH="$PYTHONPATH:$DEFAULT_PKGS/usr/lib/python3/dist-packages:/usr/lib/python3/dist-packages"
    export LD_LIBRARY_PATH="$DEFAULT_PKGS/usr/lib/x86_64-linux-gnu:$DEFAULT_PKGS/usr/lib/x86_64-linux-gnu/blas:$DEFAULT_PKGS/usr/lib/x86_64-linux-gnu/lapack:${LD_LIBRARY_PATH:-}"
    if [[ -d "$DEFAULT_PKGS/usr/share/matplotlib/mpl-data" ]]; then
        export MATPLOTLIBRC="$DEFAULT_PKGS/usr/share/matplotlib/mpl-data"
    fi
fi

export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/mplconfig}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
mkdir -p "$MPLCONFIGDIR"

python3 "$SCRIPT_DIR/main.py" "$@"

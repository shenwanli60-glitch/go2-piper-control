#!/usr/bin/env bash
# Run in a local Linux desktop terminal. No root privileges or server changes.
set -eu
root="$(cd -- "$(dirname -- "$0")" && pwd)"
envdir="$root/.viewer-venv"
py="$envdir/bin/python"
if [ ! -x "$py" ]; then
    python3 -m venv "$envdir" || {
        echo 'Cannot create the viewer environment. On Ubuntu check python3-venv.' >&2
        exit 1
    }
fi
if ! "$py" -c 'import mujoco, mujoco.viewer, glfw; assert mujoco.__version__ == "3.3.7"' 2>/dev/null; then
    "$py" -m pip install 'mujoco==3.3.7'
fi
exec "$py" "$root/ssh_viewer.py" "$@"

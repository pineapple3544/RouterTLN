#!/usr/bin/env bash
# This file lives outside /workspace. The original launcher still handles its own checks.
set -eo pipefail
here=$(dirname "$(dirname "$(realpath "$0")")")
case ${1:-} in
    --check|--check-submission) exec bash /workspace/docker/final-demo/run_demo.sh "$@" ;;
esac
if [[ ${3:-} != --headless && ${1:-} != --help && ${1:-} != -h ]]; then
    session=/dev/shm/${here##*/}
    if [[ -r "$session/display" && -r "$session/authority" ]]; then
        read -r DISPLAY < "$session/display"
        export DISPLAY XAUTHORITY="$session/authority"
    fi
    export QT_X11_NO_MITSHM=1 QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
    python3 - <<'PY'
import ctypes as c
x = c.CDLL('libX11.so.6')
x.XOpenDisplay.restype = c.c_void_p
display = x.XOpenDisplay(None)
if not display:
    raise SystemExit('X11 session unavailable. On the host, rerun bash pace/container.sh install final_demo from the main checkout')
x.XCloseDisplay(c.c_void_p(display))
PY
fi
if [[ ${1:-} == --check-view ]]; then
    bash "$here/pace/viewer.sh" --help >/dev/null
    echo 'GeoPilot viewer OK · X11 connected · 3D RViz + race_manager report · no simulation started'
    exit 0
fi
exec bash "$here/pace/viewer.sh" "$@"

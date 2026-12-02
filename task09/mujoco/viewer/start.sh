#!/bin/sh
set -eu

# Only websockify is reachable through the published localhost port.
x11vnc -display "$DISPLAY" -localhost -rfbport 5900 -forever -shared -nopw -quiet &
websockify --web=/usr/share/novnc 6080 127.0.0.1:5900 &

# Without a window manager GLFW uses a fraction of the virtual desktop.
xdotool search --sync --onlyvisible --name MuJoCo windowmove 0 0 windowsize 1280 720 &
exec python -m mujoco.viewer --mjcf=/lesson/elbow.xml

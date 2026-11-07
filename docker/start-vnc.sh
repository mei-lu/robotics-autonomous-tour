#!/usr/bin/env bash
# Virtual X display + XFCE desktop, served at http://localhost:6080/vnc.html
set -euo pipefail

Xvfb :1 -screen 0 1600x900x24 -ac +extension GLX +render -noreset &
for _ in $(seq 1 40); do
  xdpyinfo -display :1 >/dev/null 2>&1 && break
  sleep 0.25
done

startxfce4 >/tmp/xfce.log 2>&1 &
x11vnc -display :1 -localhost -nopw -forever -shared -rfbport 5900 >/tmp/x11vnc.log 2>&1 &
websockify --web=/usr/share/novnc/ 6080 localhost:5900 >/tmp/novnc.log 2>&1 &
echo "Desktop ready: http://localhost:6080/vnc.html"
wait -n

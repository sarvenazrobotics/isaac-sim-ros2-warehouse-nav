#!/bin/bash
export ROS_DOMAIN_ID=42
set -e
export DISPLAY=:99
export OMNI_KIT_ALLOW_ROOT=1
# 1. virtual display
rm -f /tmp/.X99-lock; rm -rf /tmp/.X11-unix/X99
Xvfb :99 -screen 0 1920x1080x24 -ac +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
for i in $(seq 1 30); do xdpyinfo -display :99 >/dev/null 2>&1 && break; sleep 1; done
# 2. window manager
fluxbox >/tmp/fluxbox.log 2>&1 &
# 3. VNC server (loopback only) + noVNC web bridge (loopback only)
x11vnc -display :99 -localhost -forever -shared -passwd isaacdemo -rfbport 5900 -o /tmp/x11vnc.log &
websockify --web=/usr/share/novnc 0.0.0.0:6080 localhost:5900 >/tmp/novnc.log 2>&1 &
# 4. full Isaac Sim GUI (with window) on the virtual display
cd /isaac-sim
exec ./isaac-sim.sh --exec /ws/sim/boot_scene.py

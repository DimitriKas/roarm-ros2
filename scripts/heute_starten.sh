#!/bin/bash
# Alles fuer die Erkennung sauber neu starten (Dimitri, 07.12.2026)
set -e
BRIO=/dev/v4l/by-path/pci-0000:02:00.0-usb-0:10:1.0-video-index0

echo "== 1. Alte Prozesse beenden"
pkill -f v4l2_camera || true
pkill -f rectify_node || true
pkill -f "roarm_vision/erkennung" || true
pkill -f driver_node || true
pkill -f rviz2 || true
pkill -f robot_state_publisher || true
sleep 2

echo "== 2. Kamera-Setup auf die Farbkamera umstellen"
sed -i "s#/dev/v4l/by-id/[^ ]*video-index0#$BRIO#g; s#/dev/video0#$BRIO#g" ~/ros2_ws/scripts/kamera_setup.sh
grep -c "$BRIO" ~/ros2_ws/scripts/kamera_setup.sh >/dev/null && echo "   kamera_setup.sh OK"

echo "== 3. Bauen"
cd ~/ros2_ws
colcon build --symlink-install --packages-select roarm_bringup roarm_vision
source install/setup.bash
ls install/roarm_bringup/share/roarm_bringup/config/brio_calibration.yaml && echo "   Kalibrierung installiert OK"
echo "== Fertig. Jetzt: ros2 launch roarm_bringup view_real.launch.py"

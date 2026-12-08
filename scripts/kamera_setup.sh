#!/bin/bash
# Fixe Kamera-Einstellungen für die Logitech BRIO (Draufsicht RoArm-Box)
# Nach dem Start des Kamera-Nodes ausführen: bash ~/ros2_ws/scripts/kamera_setup.sh

CAM=/dev/v4l/by-path/pci-0000:02:00.0-usb-0:10:1.0-video-index0

v4l2-ctl -d $CAM -c focus_automatic_continuous=0
v4l2-ctl -d $CAM -c focus_absolute=0
sleep 1
v4l2-ctl -d $CAM -c focus_absolute=100
v4l2-ctl -d $CAM -c power_line_frequency=1
v4l2-ctl -d $CAM -c auto_exposure=1
v4l2-ctl -d $CAM -c exposure_time_absolute=156
v4l2-ctl -d $CAM -c exposure_dynamic_framerate=0
v4l2-ctl -d $CAM -c white_balance_automatic=0
v4l2-ctl -d $CAM -c white_balance_temperature=6000

echo "Kamera-Einstellungen gesetzt:"
v4l2-ctl -d $CAM --list-ctrls | grep -E "focus|exposure|white_balance"

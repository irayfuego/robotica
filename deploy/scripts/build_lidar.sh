#!/bin/bash
# ── build_lidar.sh ────────────────────────────────────────────────────────────
# Recompila SOLO el driver C++ del LIDAR (m1ct_d2) en el Pi de 2 GB.
# Compilar C++ (rclcpp) sin swap lo CONGELA por OOM, asi que crea un swap
# TEMPORAL y lo borra al terminar (NO se deja swap permanente en la SD: el swap
# habitual del robot es zram, ver deploy/install.sh).
# Log: /tmp/build_lidar.log   (lanzar detached: nohup ~/build_lidar.sh &)

SWAP_TEMP=/var/swap-colcon.img
set +e
source /opt/ros/jazzy/setup.bash

sudo systemctl stop robot-bringup.service 2>/dev/null

sudo fallocate -l 2G "$SWAP_TEMP" && sudo chmod 600 "$SWAP_TEMP" \
  && sudo mkswap "$SWAP_TEMP" >/dev/null && sudo swapon -p 10 "$SWAP_TEMP"

cd /home/mimavi/robotica_ws
MAKEFLAGS=-j1 colcon build --packages-select m1ct_d2 --parallel-workers 1 --executor sequential >> /tmp/build_lidar.log 2>&1
RC=$?

sudo swapoff "$SWAP_TEMP" 2>/dev/null
sudo rm -f "$SWAP_TEMP"

if [ $RC -eq 0 ]; then
  echo 'BUILD_OK' >> /tmp/build_lidar.log
  sudo systemctl start robot-bringup
else
  echo 'BUILD_FAILED' >> /tmp/build_lidar.log
fi

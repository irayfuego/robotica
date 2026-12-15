#!/bin/bash
# ── robot_start.sh ────────────────────────────────────────────────────────────
# Arranca el bringup completo del robot Mecanum.
# Invocado por systemd: robot-bringup.service
# Logs en: journalctl -u robot-bringup -f
#          /tmp/robot_bringup.log

set -e

# Esperar a que el hardware USB esté disponible (CH340, RRC Lite)
sleep 5

# Entorno ROS
source /opt/ros/jazzy/setup.bash
source /home/mimavi/robotica_ws/install/setup.bash

export ROS_DOMAIN_ID=0
# Descubrimiento solo local: no depende de que eth0/wlan0 tengan portadora al arrancar
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# Par unicast a 127.0.0.1: lo no tiene MULTICAST y sin ruta (DHCP aun no listo) el multicast no llega
export ROS_STATIC_PEERS=127.0.0.1

# Log con timestamp
exec >> /tmp/robot_bringup.log 2>&1
echo "========================================"
echo "$(date): Arrancando robot bringup..."
echo "========================================"

# Lanzar bringup completo (con hardware real)
# Quitar use_camera:=false si la HuskyLens está conectada
MODE=$(cat /home/mimavi/robot_mode 2>/dev/null || echo mapping)
echo "$(date): modo seleccionado: $MODE"
# En MAPEO: ojos y voz PARADOS (foco absoluto de CPU en SLAM).
# En navegacion/completo: ojos activos.
if [ "$MODE" = "mapping" ] || [ "$MODE" = "navigation" ]; then
    sudo -n systemctl stop robot_eyes.service 2>/dev/null || true
else
    sudo -n systemctl start robot_eyes.service 2>/dev/null || true
fi
case "$MODE" in
  navigation) MAP=$(cat /home/mimavi/robot_map 2>/dev/null || echo /home/mimavi/maps/casa.yaml)
              # Escribir el mapa en el yaml instalado: el arg map:= se pierde
              # en localization_launch de nav2 (map_server quedaba vacio).
              NAVP=/home/mimavi/robotica_ws/src/robotica_bringup/config/nav2_params.yaml
              sed -i "s|^\(\s*yaml_filename:\).*|\1 $MAP|" "$NAVP"
              echo "$(date): mapa para navegacion: $MAP"
              exec ros2 launch robotica_bringup navigation.launch.py map:="$MAP" ;;
  full)       exec ros2 launch robotica_bringup robot.launch.py use_camera:=false ;;
  *)          exec ros2 launch robotica_bringup mapping.launch.py ;;
esac


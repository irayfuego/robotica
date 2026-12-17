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
# Descubrimiento solo local con perfil Fast DDS (SHM + UDP en 127.0.0.1): no anuncia las IP de
# eth0/wlan0, asi sobrevive a que las interfaces suban o bajen. OJO: ROS_AUTOMATIC_DISCOVERY_RANGE
# hace que rmw añada sus propios transportes y anule el perfil, por eso se quita.
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/mimavi/robotica_ws/deploy/config/fastdds_local.xml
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
# Traccion: 4wd (por defecto) o 2wd (2 ruedas traseras + rueda loca)
DRIVE=$(tr -d '[:space:]' 2>/dev/null < /home/mimavi/robot_drive || true)
DRIVE=${DRIVE:-4wd}
case "$DRIVE" in
  4wd|2wd) ;;
  *) echo "$(date): ERROR: traccion no valida en /home/mimavi/robot_drive: '$DRIVE' (use 4wd o 2wd)"
     exit 1 ;;
esac
echo "$(date): traccion: $DRIVE"
# Pausa del LIDAR: segundos sin actividad antes de pausar sus barridos (0 = nunca, por defecto).
# No ahorra bateria (el motor sigue girando). Un valor no valido NO aborta el arranque: se avisa y se usa 0.
LIDAR_S=$(tr -d '[:space:]' 2>/dev/null < /home/mimavi/robot_lidar_reposo || true)
LIDAR_S=${LIDAR_S:-0}
case "$LIDAR_S" in
  ''|*[!0-9]*) LIDAR_VALIDO=no ;;
  *) if [ "${#LIDAR_S}" -le 4 ] && [ "$LIDAR_S" -le 3600 ]; then LIDAR_VALIDO=si; else LIDAR_VALIDO=no; fi ;;
esac
if [ "$LIDAR_VALIDO" != si ]; then
    echo "$(date): AVISO: reposo del LIDAR no valido en /home/mimavi/robot_lidar_reposo: '$LIDAR_S' (use un entero entre 0 y 3600); uso 0"
    LIDAR_S=0
fi
# Sin ceros a la izquierda (ni notacion octal rara): 007 -> 7
LIDAR_S=$((10#$LIDAR_S))
echo "$(date): lidar en reposo tras: $LIDAR_S s"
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
              exec ros2 launch robotica_bringup navigation.launch.py map:="$MAP" drive:="$DRIVE" lidar_reposo_s:="$LIDAR_S" ;;
  full)       exec ros2 launch robotica_bringup robot.launch.py use_camera:=false drive:="$DRIVE" lidar_reposo_s:="$LIDAR_S" ;;
  *)          exec ros2 launch robotica_bringup mapping.launch.py drive:="$DRIVE" lidar_reposo_s:="$LIDAR_S" ;;
esac


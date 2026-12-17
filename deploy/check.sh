#!/usr/bin/env bash
# =============================================================================
# check.sh -- informe de salud del robot (OK / FALLO / AVISO por linea)
#
# Uso:  ~/robotica_ws/deploy/check.sh
#
# Codigo de salida: 0 si todo lo CRITICO esta bien; 1 si algo critico falla.
#   CRITICO: servicio robot-bringup, /dev/ttyACM0 (RRC Lite), LIDAR, nodos ROS
#            del modo activo y tasas de /scan, /odom e /imu/data_raw.
#   NO critico (solo informa): throttled, memoria, zram, mando, ojos, panel.
#
# Las tasas se miden con una sonda rclpy (QoS best_effort, como /scan); el CLI
# `ros2 topic hz` desde fuera NO ve /scan por la QoS y daria falsos negativos.
# =============================================================================
set -u

ROBOT_HOME="/home/mimavi"
CRITICOS=0
AVISOS=0

C_RED=$'\033[0;31m'; C_GRN=$'\033[0;32m'; C_YEL=$'\033[1;33m'; C_RST=$'\033[0m'
ok()    { echo "${C_GRN}[ OK  ]${C_RST} $*"; }
fallo() { echo "${C_RED}[FALLO]${C_RST} $*"; }
aviso() { echo "${C_YEL}[AVISO]${C_RST} $*"; }
# resultado <critico:si|no> <0|1 = bien|mal> <texto OK> <texto FALLO>
resultado() {
    if [ "$2" -eq 0 ]; then ok "$3"
    else
        fallo "$4"
        if [ "$1" = "si" ]; then CRITICOS=$((CRITICOS + 1)); else AVISOS=$((AVISOS + 1)); fi
    fi
}

MODO="$(cat "${ROBOT_HOME}/robot_mode" 2>/dev/null || echo mapping)"
echo "==== Informe de salud del robot ($(date '+%F %T')) -- modo: ${MODO} ===="

# --------------------------------------------------------------------------- #
echo "-- Servicios --"
for s in robot-bringup robot-panel; do
    crit=no; [ "$s" = "robot-bringup" ] && crit=si
    if systemctl is-active --quiet "$s.service"; then resultado "$crit" 0 "servicio $s activo" ""
    else resultado "$crit" 1 "" "servicio $s NO activo ($(systemctl is-active "$s.service" 2>/dev/null))"; fi
done
# En mapeo/navegacion robot_start.sh PARA los ojos a proposito (RAM del Pi de 2 GB)
if systemctl is-active --quiet robot_eyes.service; then
    ok "servicio robot_eyes activo"
elif [ "${MODO}" = "mapping" ] || [ "${MODO}" = "navigation" ]; then
    ok "servicio robot_eyes parado (esperado en modo ${MODO})"
else
    resultado no 1 "" "servicio robot_eyes NO activo (modo ${MODO} deberia tenerlo)"
fi

# --------------------------------------------------------------------------- #
echo "-- Sistema --"
if command -v vcgencmd >/dev/null 2>&1; then
    T="$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)"
    [ "${T}" = "0x0" ]; resultado no $? "throttled = 0x0 (alimentacion y temperatura bien)" \
        "throttled = ${T:-?} (subtension/temperatura: revisa fuente/bateria; 0x50000 = ocurrio en el pasado)"
    TEMP="$(vcgencmd measure_temp 2>/dev/null | cut -d= -f2)"; [ -n "${TEMP}" ] && echo "         temperatura: ${TEMP}"
else
    aviso "vcgencmd no instalado (paquete libraspberrypi-bin)"; AVISOS=$((AVISOS + 1))
fi

DISP_MB="$(free -m | awk '/^Mem:/{print $7}')"
[ "${DISP_MB:-0}" -ge 150 ]; resultado no $? "memoria disponible: ${DISP_MB} MiB" \
    "memoria disponible BAJA: ${DISP_MB:-?} MiB (<150)"

swapon --show=NAME,SIZE,USED --noheadings 2>/dev/null | grep -q zram
resultado no $? "zram activo: $(swapon --show=NAME,SIZE,USED --noheadings 2>/dev/null | grep zram | tr -s ' ')" \
    "zram NO activo (reinicia si acabas de instalar)"
if swapon --show=NAME --noheadings 2>/dev/null | grep -Eq '^/(swapfile|swap\.img|var/swap)'; then
    resultado no 1 "" "hay un swap en FICHERO activo (deberia ser solo zram; desgasta la SD)"
fi

# --------------------------------------------------------------------------- #
echo "-- Dispositivos --"
[ -e /dev/ttyACM0 ]; resultado si $? "/dev/ttyACM0 presente (RRC Lite)" "/dev/ttyACM0 AUSENTE (RRC Lite no conectada o sin alimentar)"
[ -e /dev/sc_mini ]; resultado si $? "/dev/sc_mini presente (LIDAR, regla udev)" "/dev/sc_mini AUSENTE (LIDAR no conectado o falta la regla udev)"
[ -e /dev/input/js0 ]; resultado no $? "/dev/input/js0 presente (mando)" "/dev/input/js0 AUSENTE (mando/dongle apagado o desconectado)"
aplay -l 2>/dev/null | grep -qi googlevoi
resultado no $? "audio I2S (sndrpigooglevoi) presente" "audio I2S no detectado (overlay googlevoicehat / reinicio / cableado)"

# --------------------------------------------------------------------------- #
echo "-- ROS 2 --"
if [ ! -f "${ROBOT_HOME}/robotica_ws/install/setup.bash" ]; then
    resultado si 1 "" "workspace sin compilar (falta install/setup.bash)"
else
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    # shellcheck disable=SC1091
    source "${ROBOT_HOME}/robotica_ws/install/setup.bash"
    set -u
    unset ROS_AUTOMATIC_DISCOVERY_RANGE
    export ROS_DOMAIN_ID=0 ROS_STATIC_PEERS=127.0.0.1 FASTRTPS_DEFAULT_PROFILES_FILE="${ROBOT_HOME}/robotica_ws/deploy/config/fastdds_local.xml"

    # --no-daemon: un daemon arrancado antes con otro entorno no ve nada.
    # --spin-time 5: con descubrimiento solo local tarda unos segundos en ver todos.
    NODOS="$(timeout 30 ros2 node list --no-daemon --spin-time 5 2>/dev/null | sort -u || true)"
    # Nodos comunes + los propios de cada modo
    COMUNES="/rrc_lite_node /m1ct_d2_node /ekf_filter_node /foxglove_bridge /joy_node /teleop_twist_joy_node"
    case "${MODO}" in
        navigation) ESPECIFICOS="/amcl /map_server /controller_server /planner_server /bt_navigator /twist_mux" ;;
        full)       ESPECIFICOS="/slam_toolbox /controller_server /planner_server /bt_navigator /twist_mux" ;;
        *)          ESPECIFICOS="/slam_toolbox" ;;
    esac
    FALTAN=""
    for n in ${COMUNES} ${ESPECIFICOS}; do
        echo "${NODOS}" | grep -qx "$n" || FALTAN="${FALTAN} $n"
    done
    if [ -z "${FALTAN}" ]; then
        ok "nodos ROS presentes (modo ${MODO}): ${COMUNES} ${ESPECIFICOS}"
    else
        # joy/teleop son comodos pero no esenciales para considerar vivo el robot
        CRIT_FALTAN=""
        for n in ${FALTAN}; do
            case "$n" in /joy_node|/teleop_twist_joy_node) : ;; *) CRIT_FALTAN="${CRIT_FALTAN} $n" ;; esac
        done
        if [ -n "${CRIT_FALTAN}" ]; then resultado si 1 "" "faltan nodos ROS:${FALTAN}"
        else resultado no 1 "" "faltan nodos ROS (no esenciales):${FALTAN}"; fi
    fi

    # Pausa del LIDAR: si el nodo /lidar_reposo tiene pausados los barridos, la sonda de /scan
    # daria un falso fallo. Se le pide reanudar y se espera a que gire antes de medir.
    if echo "${NODOS}" | grep -qx "/lidar_reposo"; then
        if timeout 20 ros2 topic pub --once /lidar_reposo/despertar std_msgs/msg/Empty "{}" >/dev/null 2>&1; then
            sleep 3
            ESTADO_LIDAR=""
            for _ in 1 2 3; do
                ESTADO_LIDAR="$(timeout 5 ros2 topic echo --once --no-daemon --field data \
                    --qos-reliability reliable --qos-durability transient_local \
                    /lidar_reposo/estado 2>/dev/null | head -n1 || true)"
                [ "${ESTADO_LIDAR}" = "girando" ] && break
                sleep 1
            done
            if [ "${ESTADO_LIDAR}" = "girando" ]; then
                ok "LIDAR girando (se pide reanudar la pausa antes de medir)"
            else
                aviso "Pausa del LIDAR: peticion de reanudar enviada pero el estado es '${ESTADO_LIDAR:-desconocido}' (si /scan falla abajo, revisa el LIDAR)"
                AVISOS=$((AVISOS + 1))
            fi
        else
            aviso "Pausa del LIDAR: no se pudo publicar /lidar_reposo/despertar (la prueba de /scan puede fallar si estaba en pausa)"
            AVISOS=$((AVISOS + 1))
        fi
    fi

    # Sonda de tasas: 6 s escuchando /scan /odom /imu/data_raw /joy
    SONDA="$(timeout 40 python3 - <<'PY' 2>/dev/null || true
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu, Joy
from nav_msgs.msg import Odometry

TOPICS = [("/scan", LaserScan), ("/odom", Odometry),
          ("/imu/data_raw", Imu), ("/joy", Joy)]
DUR = 6.0
rclpy.init()
n = Node("check_sonda")
cnt = {t: 0 for t, _ in TOPICS}
def mk(t):
    def cb(_m):
        cnt[t] += 1
    return cb
for t, ty in TOPICS:
    n.create_subscription(ty, t, mk(t), qos_profile_sensor_data)
fin = time.time() + DUR
while time.time() < fin:
    rclpy.spin_once(n, timeout_sec=0.2)
for t, _ in TOPICS:
    print("%s %.1f" % (t, cnt[t] / DUR))
n.destroy_node()
rclpy.shutdown()
PY
)"
    tasa() { echo "${SONDA}" | awk -v t="$1" '$1==t{print $2}'; }
    # Minimos razonables: /scan ~9-10 Hz, /odom ~20 Hz (EKF), /imu ~20-50 Hz
    for par in "/scan:5" "/odom:5" "/imu/data_raw:5"; do
        t="${par%%:*}"; minimo="${par##*:}"
        hz="$(tasa "$t")"; hz="${hz:-0}"
        awk -v h="${hz}" -v m="${minimo}" 'BEGIN{exit !(h>=m)}'
        resultado si $? "${t}: ${hz} Hz" "${t}: ${hz} Hz (minimo ${minimo}) -- sin datos o muy lento"
    done
    hz="$(tasa /joy)"; hz="${hz:-0}"
    if awk -v h="${hz}" 'BEGIN{exit !(h>0)}'; then ok "/joy: ${hz} Hz"
    else aviso "/joy: sin mensajes (normal si no tocas el mando; pulsa un boton y repite)"; fi
fi

# --------------------------------------------------------------------------- #
echo
if [ "${CRITICOS}" -eq 0 ]; then
    ok "RESUMEN: sin fallos criticos (${AVISOS} no criticos)"
    exit 0
else
    fallo "RESUMEN: ${CRITICOS} fallos CRITICOS y ${AVISOS} no criticos"
    exit 1
fi

#!/usr/bin/env bash
# =============================================================================
# install.sh -- reinstalacion COMPLETA y reproducible del robot en un Pi nuevo
#
# Partiendo de una microSD recien flasheada con Ubuntu Server 24.04 LTS arm64
# (usuario `mimavi`) y de este repositorio clonado en ~/robotica_ws, deja el
# robot listo: ROS 2 Jazzy + Nav2 + SLAM + dependencias, modelos de voz, zram,
# boot config, udev, servicios systemd y workspace compilado.
#
# Uso (como mimavi, NO como root; pedira sudo cuando haga falta):
#   cd ~/robotica_ws
#   ./deploy/install.sh [--mapas /ruta/a/carpeta_con_mapas] [--sin-build]
#
# Opciones:
#   --mapas DIR   copia *.pgm/*.yaml de DIR a ~/maps y deja `casa_final` como
#                 mapa activo de navegacion (los mapas NO estan en el repo)
#   --sin-build   no compila el workspace (solo instala dependencias/servicios)
#   -h, --help    esta ayuda
#
# Es IDEMPOTENTE: se puede relanzar sin romper nada (salta lo ya hecho).
# Log completo en ~/install_robot.log
#
# REGLA: en el Pi no se cambia nada que no este antes en el repositorio.
# =============================================================================
set -euo pipefail

# --------------------------------------------------------------------------- #
# Constantes
# --------------------------------------------------------------------------- #
ROBOT_USER="mimavi"
ROBOT_HOME="/home/${ROBOT_USER}"
WS_DIR="${ROBOT_HOME}/robotica_ws"
LOG_FILE="${ROBOT_HOME}/install_robot.log"
SWAP_TEMP="/var/swap-colcon.img"          # swap TEMPORAL solo para compilar
SWAP_TEMP_MB=2048

VOSK_URL="https://alphacephei.com/vosk/models/vosk-model-small-es-0.42.zip"
VOSK_DIR="${ROBOT_HOME}/vosk-model-es"    # ruta que espera robot_eyes_params.yaml
PIPER_DIR="${ROBOT_HOME}/piper-voices"    # idem (piper_model / furby_model)
PIPER_BASE="https://huggingface.co/rhasspy/piper-voices/resolve/main/es/es_ES"
PIPER_VOCES=("davefx" "sharvard")         # es_ES-<voz>-medium.onnx (+ .onnx.json)

MAPAS_ORIGEN=""
HACER_BUILD=1
REINICIO_NECESARIO=0

# --------------------------------------------------------------------------- #
# Utilidades de salida
# --------------------------------------------------------------------------- #
C_RED=$'\033[0;31m'; C_GRN=$'\033[0;32m'; C_YEL=$'\033[1;33m'
C_BLU=$'\033[0;34m'; C_RST=$'\033[0m'
N_PASO=0
TOTAL_PASOS=13

paso()  { N_PASO=$((N_PASO + 1)); echo; echo "${C_BLU}=== [${N_PASO}/${TOTAL_PASOS}] $* ===${C_RST}"; }
info()  { echo "${C_BLU}[INFO]${C_RST} $*"; }
ok()    { echo "${C_GRN}[OK]${C_RST} $*"; }
aviso() { echo "${C_YEL}[AVISO]${C_RST} $*"; }
fallo() { echo "${C_RED}[ERROR]${C_RST} $*" >&2; exit 1; }

uso() { sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 0; }

# --------------------------------------------------------------------------- #
# Argumentos
# --------------------------------------------------------------------------- #
while [ $# -gt 0 ]; do
    case "$1" in
        --mapas)     [ $# -ge 2 ] || fallo "--mapas necesita una carpeta"; MAPAS_ORIGEN="$2"; shift 2 ;;
        --sin-build) HACER_BUILD=0; shift ;;
        -h|--help)   uso ;;
        *)           fallo "opcion desconocida: $1 (usa --help)" ;;
    esac
done

# Directorio del repo = padre de deploy/ (donde vive este script)
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPLOY_DIR="${REPO_DIR}/deploy"

# Todo lo que sale se guarda tambien en el log
exec > >(tee -a "${LOG_FILE}") 2>&1
echo "install.sh arrancado: $(date)  (log: ${LOG_FILE})"

# Variables no interactivas para apt (primer arranque de Ubuntu: lock de
# unattended-upgrades, needrestart preguntando, conf files...)
export DEBIAN_FRONTEND=noninteractive
export NEEDRESTART_MODE=a
APT_OPTS=(-y -o DPkg::Lock::Timeout=900 -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold)
apt_get() { sudo -E apt-get "${APT_OPTS[@]}" "$@"; }

# --------------------------------------------------------------------------- #
# 1. Preflight
# --------------------------------------------------------------------------- #
paso "Comprobaciones previas"

if [ "${EUID}" -eq 0 ]; then
    aviso "Ejecutado como root: los ficheros del HOME quedarian a nombre de root."
    fallo "Ejecuta como ${ROBOT_USER} (sin sudo); el script pedira sudo cuando haga falta."
fi
[ "$(id -un)" = "${ROBOT_USER}" ] \
    || fallo "El usuario debe ser '${ROBOT_USER}' (los servicios y scripts tienen rutas ${ROBOT_HOME}/...). Eres '$(id -un)'."

# shellcheck disable=SC1091
. /etc/os-release
[ "${ID:-}" = "ubuntu" ] && [ "${VERSION_ID:-}" = "24.04" ] \
    || fallo "Se necesita Ubuntu 24.04 LTS (detectado: ${PRETTY_NAME:-desconocido})."
[ "$(dpkg --print-architecture)" = "arm64" ] \
    || fallo "Se necesita arquitectura arm64 (detectado: $(dpkg --print-architecture))."
MODELO_PI="$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || true)"
case "${MODELO_PI}" in
    *"Raspberry Pi"*) ok "Hardware: ${MODELO_PI}" ;;
    *) fallo "No parece una Raspberry Pi (/proc/device-tree/model='${MODELO_PI}')." ;;
esac
case "${MODELO_PI}" in
    *"Pi 4"*) : ;;
    *) aviso "Pensado para Raspberry Pi 4B; detectado '${MODELO_PI}'. Continuo igualmente." ;;
esac

[ "${REPO_DIR}" = "${WS_DIR}" ] \
    || fallo "El repo debe estar clonado en ${WS_DIR} (esta en ${REPO_DIR}): los servicios usan esa ruta."
[ -d "${REPO_DIR}/.git" ] && [ -f "${DEPLOY_DIR}/boot-config-snippet.txt" ] \
    || fallo "No parece el checkout del repo (falta .git o deploy/boot-config-snippet.txt)."

info "Pidiendo sudo (se mantiene vivo mientras dure el script)..."
sudo -v
( while true; do sudo -n true 2>/dev/null; sleep 50; kill -0 "$$" 2>/dev/null || exit; done ) &
SUDO_KEEPALIVE_PID=$!

# Hora correcta: sin RTC en el Pi, certificados HTTPS y apt fallan si esta mal
for _ in $(seq 1 30); do
    [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo no)" = "yes" ] && break
    sleep 2
done
if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo no)" = "yes" ]; then
    ok "Reloj sincronizado por NTP"
else
    aviso "El reloj no esta sincronizado (hora actual: $(date)). Si apt/HTTPS fallan, revisa la red."
fi

curl -fsS -o /dev/null --max-time 15 https://github.com || fallo "Sin acceso a Internet (github.com)."
ok "Preflight correcto (Ubuntu ${VERSION_ID} ${MODELO_PI})"

# --------------------------------------------------------------------------- #
# 2. Actualizacion completa del sistema
# --------------------------------------------------------------------------- #
paso "apt update + full-upgrade (TODO de golpe, antes de instalar ROS)"
# Algunas imagenes de Ubuntu para la Pi traen ubuntu.sources solo con `noble` y
# `noble-security`. Sin `noble-updates`, los paquetes -dev del release piden
# versiones de librerias mas viejas que las instaladas y apt falla con
# "held broken packages". Se activan noble-updates y noble-backports.
UBU_SRC=/etc/apt/sources.list.d/ubuntu.sources
if [ -f "$UBU_SRC" ] && ! grep -qE '^Suites:.*noble-updates' "$UBU_SRC"; then
    sudo cp -n "$UBU_SRC" "${UBU_SRC}.orig"
    sudo sed -i -E 's/^Suites:[[:space:]]*noble[[:space:]]*$/Suites: noble noble-updates noble-backports/' "$UBU_SRC"
    grep -qE '^Suites:.*noble-updates' "$UBU_SRC" || fallo "No pude activar noble-updates en $UBU_SRC"
    ok "Activados noble-updates y noble-backports en $UBU_SRC"
fi
apt_get update
apt_get full-upgrade
# Si se actualizo el kernel/firmware hay que reiniciar antes de que algunas
# cosas (zram, overlays) funcionen: se avisa al final.
if [ -f /var/run/reboot-required ]; then
    REINICIO_NECESARIO=1
    aviso "El sistema pide reinicio (kernel/firmware nuevo). Se avisara al final."
fi
ok "Sistema actualizado"

# --------------------------------------------------------------------------- #
# 3. Fuente apt de ROS 2 Jazzy (metodo oficial: paquete ros2-apt-source)
# --------------------------------------------------------------------------- #
paso "Repositorio apt de ROS 2 Jazzy"
apt_get install curl gnupg ca-certificates software-properties-common locales
sudo add-apt-repository -y universe >/dev/null

instalar_fuente_ros() {
    local codename ver deb
    codename="${UBUNTU_CODENAME:-${VERSION_CODENAME}}"
    if dpkg -s ros2-apt-source >/dev/null 2>&1; then
        ok "ros2-apt-source ya instalado"; return 0
    fi
    # Metodo oficial: .deb ros2-apt-source de ros-infrastructure (clave + fuente)
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
           | grep -F tag_name | awk -F\" '{print $4}' || true)"
    if [ -n "${ver}" ]; then
        deb="/tmp/ros2-apt-source.deb"
        if curl -fsSL -o "${deb}" \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb" \
            && sudo dpkg -i "${deb}"; then
            ok "ros2-apt-source ${ver} instalado"; return 0
        fi
    fi
    # Respaldo: clave + fuente a mano (metodo clasico)
    aviso "No se pudo usar ros2-apt-source; configuro la fuente a mano (metodo clasico)."
    sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${codename} main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
}
instalar_fuente_ros
apt_get update

# --------------------------------------------------------------------------- #
# 4. TODOS los paquetes apt en UNA sola transaccion
#    (instalaciones parciales rompieron antes el EKF y Nav2: ABI de
#     ros-jazzy-diagnostic-updater). Origen de cada grupo entre parentesis.
# --------------------------------------------------------------------------- #
paso "Paquetes apt (una sola transaccion)"

APT_OBLIGATORIOS=(
    # --- Base ROS 2 Jazzy + herramientas de build (setup_ros2_jazzy.sh) ---
    ros-jazzy-ros-base ros-dev-tools
    python3-colcon-common-extensions python3-rosdep python3-vcstool
    python3-argcomplete python3-pytest
    build-essential cmake git wget nano htop unzip rsync
    python3-pip python3-dev python3-yaml
    i2c-tools libserial-dev libudev-dev libgpiod-dev python3-libgpiod
    # --- Paquetes ROS de robotica movil (setup_ros2_jazzy.sh) ---
    ros-jazzy-teleop-twist-keyboard ros-jazzy-joy
    ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro
    ros-jazzy-tf2-tools ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs
    ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs ros-jazzy-nav-msgs
    ros-jazzy-visualization-msgs ros-jazzy-diagnostic-msgs ros-jazzy-std-srvs
    ros-jazzy-rclpy ros-jazzy-rclcpp ros-jazzy-ament-cmake
    ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime
    ros-jazzy-image-transport ros-jazzy-compressed-image-transport
    ros-jazzy-camera-info-manager ros-jazzy-cv-bridge ros-jazzy-vision-msgs
    ros-jazzy-lifecycle-msgs ros-jazzy-topic-tools ros-jazzy-serial-driver
    ros-jazzy-async-web-server-cpp ros-jazzy-angles
    # --- Instalados A MANO en el Pi original (no estaban en los scripts) ---
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup        # Nav2 + AMCL + map_server + collision_monitor
    ros-jazzy-slam-toolbox                              # mapeo (online_sync_launch.py)
    ros-jazzy-robot-localization                        # EKF (ekf_node)
    ros-jazzy-joy-linux                                 # joy_linux_node (mando, mapeo y navegacion)
    ros-jazzy-teleop-twist-joy                          # teleop_node
    ros-jazzy-twist-mux                                 # navegacion
    ros-jazzy-laser-filters                             # laser_filter.yaml
    ros-jazzy-foxglove-bridge                           # puerto 8765
    ros-jazzy-diagnostic-updater                        # dependencia ABI de joy_linux/nav2
    # --- Python del sistema (robot_eyes, rrc_lite, huskylens, panel) ---
    python3-serial python3-pil python3-numpy python3-spidev
    # --- Audio / voz (voice_command_node, huskylens_tts_node, ros_node) ---
    alsa-utils sox libsox-fmt-all espeak-ng
    # --- Red / acceso ---
    openssh-client openssh-server
    # --- Memoria: zram (el modulo zram ya viene en linux-modules-*-raspi) ---
    systemd-zram-generator
    # --- Wifi: diagnostico (iw) y base de datos de paises (regulatory-domain) ---
    iw wireless-regdb
)
# Opcionales: si el paquete no existe en el repo se usa el respaldo indicado
APT_OPCIONALES=(
    python3-smbus2        # respaldo: pip smbus2 (huskylens2_ros2, gaze bridge)
    libraspberrypi-bin    # vcgencmd (panel y check.sh); sin el, el panel no muestra throttled
)

faltan=()
for p in "${APT_OBLIGATORIOS[@]}"; do
    apt-cache show "$p" >/dev/null 2>&1 || faltan+=("$p")
done
if [ "${#faltan[@]}" -gt 0 ]; then
    fallo "Paquetes apt NO encontrados: ${faltan[*]}  (revisa la fuente de ROS o los nombres)."
fi
APT_LISTA=("${APT_OBLIGATORIOS[@]}")
for p in "${APT_OPCIONALES[@]}"; do
    if apt-cache show "$p" >/dev/null 2>&1; then
        APT_LISTA+=("$p")
    else
        aviso "Paquete opcional no disponible: $p (se usara el respaldo si existe)"
    fi
done

apt_get install "${APT_LISTA[@]}"
# Quitar lo que pisa los puertos serie del LIDAR (CH340) y de la RRC (ttyACM0)
if dpkg -s brltty >/dev/null 2>&1; then
    info "Eliminando brltty (roba los CH340/ttyUSB)"; apt_get purge brltty
fi
if systemctl list-unit-files ModemManager.service >/dev/null 2>&1 \
   && systemctl list-unit-files ModemManager.service | grep -q ModemManager; then
    info "Deshabilitando ModemManager (sondea los puertos serie ttyACM/ttyUSB)"
    sudo systemctl disable --now ModemManager.service >/dev/null 2>&1 || true
    sudo systemctl mask ModemManager.service >/dev/null 2>&1 || true
fi
ok "Paquetes apt instalados"

# --------------------------------------------------------------------------- #
# 5. Dependencias Python (pip, como en el Pi original: --break-system-packages)
# --------------------------------------------------------------------------- #
paso "Dependencias Python (pip)"
PIP_ARGS=(install --user --break-system-packages --disable-pip-version-check)

pip_si_falta() {            # pip_si_falta <modulo_import> <paquete_pip>
    if python3 -c "import $1" >/dev/null 2>&1; then
        ok "Python: $1 ya disponible"
    else
        info "pip install $2"
        python3 -m pip "${PIP_ARGS[@]}" "$2"
    fi
}
pip_si_falta vosk vosk                         # STT offline (voice_command_node)
# piper-tts >= 1.3 (API PiperVoice + SynthesisConfig usada por huskylens_tts_node)
if python3 -c "from piper.voice import PiperVoice; from piper import SynthesisConfig" >/dev/null 2>&1; then
    ok "Python: piper-tts (API 1.3+) ya disponible"
else
    info "pip install piper-tts"
    python3 -m pip "${PIP_ARGS[@]}" "piper-tts>=1.3.0"
fi
pip_si_falta RPi.GPIO RPi.GPIO                 # display_driver (pantallas GC9A01)
pip_si_falta spidev spidev                     # respaldo si no vino por apt
pip_si_falta smbus2 smbus2                     # respaldo si no vino por apt

# Verificacion final de importaciones
for m in vosk RPi.GPIO spidev smbus2 serial PIL numpy yaml audioop; do
    python3 -c "import $m" >/dev/null 2>&1 && ok "import $m" || aviso "No se puede importar '$m'"
done
python3 -c "from piper.voice import PiperVoice; from piper import SynthesisConfig" >/dev/null 2>&1 \
    && ok "import piper (PiperVoice, SynthesisConfig)" || aviso "piper-tts no importa correctamente"

# --------------------------------------------------------------------------- #
# 6. Modelos de voz (no estan en git)
# --------------------------------------------------------------------------- #
paso "Modelos de voz: Vosk (STT) y Piper (TTS)"

descargar() {               # descargar <url> <destino>  (reanuda, reintenta)
    local url="$1" dest="$2" n
    for n in 1 2 3 4 5 6 7 8; do
        if curl -fL --retry 3 --retry-delay 2 --connect-timeout 20 -C - -o "${dest}" "${url}"; then
            return 0
        fi
        aviso "Descarga fallida (intento ${n}), reintento..."; sleep 3
    done
    return 1
}
tamano() { stat -c%s "$1" 2>/dev/null || echo 0; }

# --- Vosk: el zip trae la carpeta vosk-model-small-es-0.42 -> se renombra ---
if [ -d "${VOSK_DIR}/am" ] && [ -d "${VOSK_DIR}/graph" ]; then
    ok "Vosk: ${VOSK_DIR} ya existe"
else
    ZIP_VOSK="/tmp/vosk-model-small-es-0.42.zip"
    rm -f "${ZIP_VOSK}"
    info "Descargando Vosk (~40 MB): ${VOSK_URL}"
    descargar "${VOSK_URL}" "${ZIP_VOSK}" || fallo "No se pudo descargar el modelo Vosk."
    [ "$(tamano "${ZIP_VOSK}")" -gt 30000000 ] || fallo "Modelo Vosk demasiado pequeno (descarga truncada)."
    unzip -tq "${ZIP_VOSK}" >/dev/null || fallo "El zip de Vosk esta corrupto."
    TMP_VOSK="$(mktemp -d "${ROBOT_HOME}/.vosk-XXXXXX")"
    unzip -q "${ZIP_VOSK}" -d "${TMP_VOSK}"
    rm -rf "${VOSK_DIR}"
    mv "${TMP_VOSK}/vosk-model-small-es-0.42" "${VOSK_DIR}"
    rm -rf "${TMP_VOSK}" "${ZIP_VOSK}"
    [ -d "${VOSK_DIR}/am" ] || fallo "El modelo Vosk no tiene la estructura esperada."
    ok "Vosk instalado en ${VOSK_DIR}"
fi

# --- Piper: onnx (~60 MB) + json; se verifica con el sha256 que publica HF ---
mkdir -p "${PIPER_DIR}"
verificar_hf() {            # verificar_hf <url> <fichero>: sha256 (x-linked-etag) o, si no, solo tamano
    local url="$1" f="$2" esperado real
    esperado="$(curl -fsSIL "${url}" 2>/dev/null | tr -d '\r' \
                | awk 'tolower($1)=="x-linked-etag:"{gsub(/"/,"",$2); print $2}' | tail -n1 || true)"
    if [ "${#esperado}" -eq 64 ]; then
        real="$(sha256sum "${f}" | cut -d' ' -f1)"
        [ "${real}" = "${esperado}" ] && { ok "sha256 correcto: $(basename "${f}")"; return 0; }
        aviso "sha256 NO coincide en $(basename "${f}")"; return 1
    fi
    aviso "HuggingFace no dio sha256 para $(basename "${f}"); solo se comprueba el tamano"
    return 0
}
for voz in "${PIPER_VOCES[@]}"; do
    base="es_ES-${voz}-medium"
    for ext in "onnx" "onnx.json"; do
        f="${PIPER_DIR}/${base}.${ext}"
        url="${PIPER_BASE}/${voz}/medium/${base}.${ext}"
        minimo=1000; [ "${ext}" = "onnx" ] && minimo=50000000
        if [ "$(tamano "${f}")" -gt "${minimo}" ]; then
            ok "Piper: ${base}.${ext} ya existe"; continue
        fi
        info "Descargando ${base}.${ext}"
        rm -f "${f}.part"
        descargar "${url}" "${f}.part" || fallo "No se pudo descargar ${url}"
        [ "$(tamano "${f}.part")" -gt "${minimo}" ] || fallo "${base}.${ext} truncado"
        verificar_hf "${url}" "${f}.part" || { rm -f "${f}.part"; fallo "Checksum incorrecto en ${base}.${ext}"; }
        mv "${f}.part" "${f}"
    done
done
ok "Modelos Piper en ${PIPER_DIR}"

# --------------------------------------------------------------------------- #
# 7. Memoria y disco: zram, sin swap permanente, journald, noatime
# --------------------------------------------------------------------------- #
paso "zram (en vez de swap en la SD), journald y noatime"

# 7a. Quitar cualquier swap PERMANENTE en disco (el de 2 GB del commit 4bbae14)
for sf in /swapfile /swap.img; do
    if swapon --show=NAME --noheadings 2>/dev/null | grep -qx "${sf}"; then
        info "Desactivando swap permanente ${sf}"; sudo swapoff "${sf}" || true
    fi
    if [ -e "${sf}" ]; then info "Borrando ${sf}"; sudo rm -f "${sf}"; fi
done
if grep -Eq '^[^#].*[[:space:]]swap[[:space:]]' /etc/fstab; then
    [ -f /etc/fstab.bak-reinstalacion ] || sudo cp -a /etc/fstab /etc/fstab.bak-reinstalacion
    info "Quitando lineas de swap de /etc/fstab (copia en /etc/fstab.bak-reinstalacion)"
    sudo sed -i -E '/^[^#].*[[:space:]]swap[[:space:]]/d' /etc/fstab
fi

# 7b. zram: ~1 GB (la mitad de la RAM, tope 1024 MiB), zstd, prioridad alta
sudo tee /etc/systemd/zram-generator.conf >/dev/null <<'EOF'
# Gestionado por deploy/install.sh del repo del robot
[zram0]
zram-size = min(ram / 2, 1024)
compression-algorithm = zstd
swap-priority = 100
EOF
sudo tee /etc/sysctl.d/99-robot-zram.conf >/dev/null <<'EOF'
# Con swap en zram (RAM comprimida) conviene swappiness alto y sin read-ahead
vm.swappiness = 100
vm.page-cluster = 0
EOF
sudo sysctl --system >/dev/null || true
sudo modprobe zram 2>/dev/null || true
sudo systemctl daemon-reload
sudo systemctl restart systemd-zram-setup@zram0.service 2>/dev/null || true
if swapon --show=NAME --noheadings 2>/dev/null | grep -q zram; then
    ok "zram activo: $(swapon --show=NAME,SIZE --noheadings | grep zram | tr -s ' ')"
else
    aviso "zram aun no esta activo (el modulo puede requerir reiniciar tras el nuevo kernel)."
    REINICIO_NECESARIO=1
fi

# 7c. journald con tope (menos escrituras y espacio en la SD)
sudo mkdir -p /etc/systemd/journald.conf.d
sudo tee /etc/systemd/journald.conf.d/99-robot.conf >/dev/null <<'EOF'
[Journal]
SystemMaxUse=64M
RuntimeMaxUse=32M
EOF
sudo systemctl restart systemd-journald
ok "journald limitado a 64M"

# 7d. noatime en la raiz (menos escrituras). Seguro: se prueba con remount y se revierte si falla.
if findmnt -n -o OPTIONS / | grep -q noatime; then
    ok "noatime ya activo en /"
elif grep -Eq '^[^#][^[:space:]]*[[:space:]]+/[[:space:]]+ext4[[:space:]]+[^[:space:]]*noatime' /etc/fstab; then
    ok "noatime ya esta en fstab"
else
    [ -f /etc/fstab.bak-reinstalacion ] || sudo cp -a /etc/fstab /etc/fstab.bak-reinstalacion
    sudo cp -a /etc/fstab /etc/fstab.pre-noatime
    sudo sed -i -E '/^[^#][^[:space:]]*[[:space:]]+\/[[:space:]]+ext4[[:space:]]/ s/^([^[:space:]]+[[:space:]]+\/[[:space:]]+ext4[[:space:]]+)([^[:space:]]+)/\1\2,noatime/' /etc/fstab
    if sudo mount -o remount,noatime / ; then
        ok "noatime activado en /"
    else
        aviso "remount con noatime fallo: restauro /etc/fstab"
        sudo cp -a /etc/fstab.pre-noatime /etc/fstab
    fi
fi

# --------------------------------------------------------------------------- #
# 8. Configuracion de arranque (/boot/firmware/config.txt)
# --------------------------------------------------------------------------- #
paso "Boot config (/boot/firmware/config.txt)"
CONFIG_TXT="/boot/firmware/config.txt"
[ -f "${CONFIG_TXT}" ] || fallo "No existe ${CONFIG_TXT}"
[ -f "${CONFIG_TXT}.bak-reinstalacion" ] || sudo cp -a "${CONFIG_TXT}" "${CONFIG_TXT}.bak-reinstalacion"
ok "Copia de seguridad: ${CONFIG_TXT}.bak-reinstalacion"

# Idempotente: cada linea activa del snippet (dtparam=X / dtoverlay=Y[,args]):
#  - si ya esta identica, no se toca;
#  - si existe otra con la misma clave (mismo dtparam u overlay, p.ej. el
#    `dtoverlay=vc4-kms-v3d` por defecto de Ubuntu), se REEMPLAZA (dos
#    overlays vc4 a la vez dan problemas);
#  - si no existe, se anade al final bajo [all] dentro de un bloque marcado.
CAMBIOS="$(sudo python3 - "${DEPLOY_DIR}/boot-config-snippet.txt" "${CONFIG_TXT}" <<'PY'
import re, sys
snippet, config = sys.argv[1], sys.argv[2]

def clave(linea):
    m = re.match(r'(dtoverlay)=([^,\s]+)', linea) or re.match(r'(dtparam)=([^=\s]+)', linea)
    return (m.group(1), m.group(2)) if m else None

deseadas = [l.strip() for l in open(snippet, encoding='utf-8')
            if l.strip() and not l.lstrip().startswith('#')]
lineas = open(config, encoding='utf-8').read().split('\n')
cambios, nuevas = 0, []
for d in deseadas:
    if d in [l.strip() for l in lineas]:
        continue
    k = clave(d)
    idx = [i for i, l in enumerate(lineas)
           if not l.lstrip().startswith('#') and clave(l.strip()) == k] if k else []
    if idx:
        lineas[idx[0]] = d
        for i in reversed(idx[1:]):
            del lineas[i]
    else:
        nuevas.append(d)
    cambios += 1
if nuevas:
    while lineas and lineas[-1] == '':
        lineas.pop()
    lineas += ['', '[all]', '# >>> robotica (deploy/install.sh) >>>'] + nuevas + ['# <<< robotica <<<', '']
if cambios:
    open(config, 'w', encoding='utf-8').write('\n'.join(lineas))
print(cambios)
PY
)"
if [ "${CAMBIOS}" -gt 0 ]; then
    ok "config.txt actualizado (${CAMBIOS} lineas). REQUIERE REINICIO."
    REINICIO_NECESARIO=1
else
    ok "config.txt ya tenia todas las opciones"
fi

# --------------------------------------------------------------------------- #
# 9. Usuario, udev, sudoers
# --------------------------------------------------------------------------- #
paso "Grupos, reglas udev y sudoers"
for g in dialout input i2c spi gpio audio video; do
    if getent group "$g" >/dev/null; then
        id -nG "${ROBOT_USER}" | tr ' ' '\n' | grep -qx "$g" || { sudo usermod -aG "$g" "${ROBOT_USER}"; info "Anadido a grupo $g"; }
    else
        aviso "El grupo '$g' no existe (se omite)"
    fi
done

if ! cmp -s "${DEPLOY_DIR}/udev/sc_mini.rules" /etc/udev/rules.d/sc_mini.rules 2>/dev/null; then
    sudo install -m 0644 "${DEPLOY_DIR}/udev/sc_mini.rules" /etc/udev/rules.d/sc_mini.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger
    ok "udev: /dev/sc_mini (LIDAR CH340) instalado"
else
    ok "udev: regla ya instalada"
fi
if ! cmp -s "${DEPLOY_DIR}/udev/gpiomem.rules" /etc/udev/rules.d/99-gpiomem.rules 2>/dev/null; then
    sudo install -m 0644 "${DEPLOY_DIR}/udev/gpiomem.rules" /etc/udev/rules.d/99-gpiomem.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger /dev/gpiomem
    ok "udev: /dev/gpiomem para dialout (pantallas de los ojos) instalado"
else
    ok "udev: regla gpiomem ya instalada"
fi

# sudo sin password SOLO para lo que usan robot_start.sh y el panel (sudo -n ...)
SUDOERS_DST="/etc/sudoers.d/robot-mimavi"
if ! cmp -s "${DEPLOY_DIR}/sudoers/robot-mimavi" "${SUDOERS_DST}" 2>/dev/null; then
    sudo visudo -cf "${DEPLOY_DIR}/sudoers/robot-mimavi" >/dev/null \
        || fallo "deploy/sudoers/robot-mimavi tiene errores de sintaxis"
    sudo install -m 0440 -o root -g root "${DEPLOY_DIR}/sudoers/robot-mimavi" "${SUDOERS_DST}"
    ok "sudoers: ${SUDOERS_DST}"
else
    ok "sudoers: ya instalado"
fi

# --------------------------------------------------------------------------- #
# 10. Scripts en el HOME, entorno ROS en .bashrc y servicios systemd
# --------------------------------------------------------------------------- #
paso "Scripts del HOME, .bashrc y servicios systemd"
for f in robot_start.sh robot_motors.sh robot_test.sh build_lidar.sh \
         robot_panel.py map_versions.py panel_diagnostics.py panel_pub.py joy_test.py motor_twitch.py \
         mission_panel.py mision.py mision_sim.py vista_mision.py comparar_mapas.py lugares.py; do
    install -m 0755 "${DEPLOY_DIR}/scripts/${f}" "${ROBOT_HOME}/${f}"
done
ln -sf "${WS_DIR}/src/robot_eyes/scripts/launch_eyes.py" "${ROBOT_HOME}/launch_eyes.py"
mkdir -p "${ROBOT_HOME}/maps"
ok "Scripts copiados a ${ROBOT_HOME} (+ symlink launch_eyes.py, carpeta maps/)"

MARCA_BASHRC="# >>> robotica (deploy/install.sh) >>>"
FIN_BASHRC="# <<< robotica <<<"
touch "${ROBOT_HOME}/.bashrc"
# Idempotente: si ya hay un bloque (version antigua o actual) se elimina y se reescribe
sed -i "\|^${MARCA_BASHRC}\$|,\|^${FIN_BASHRC}\$|d" "${ROBOT_HOME}/.bashrc"
{
    cat >> "${ROBOT_HOME}/.bashrc" <<'EOF'

# >>> robotica (deploy/install.sh) >>>
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/robotica_ws/install/setup.bash" ] && source "$HOME/robotica_ws/install/setup.bash"
export ROS_DOMAIN_ID=0          # igual que los servicios systemd
unset ROS_AUTOMATIC_DISCOVERY_RANGE            # anularia el perfil Fast DDS (rmw añade sus transportes)
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/robotica_ws/deploy/config/fastdds_local.xml"   # SHM + UDP solo en 127.0.0.1
export ROS_STATIC_PEERS=127.0.0.1               # unicast por loopback (lo no tiene MULTICAST)
eval "$(register-python-argcomplete ros2)"
eval "$(register-python-argcomplete colcon)"
alias cb='cd ~/robotica_ws && colcon build --symlink-install'
alias cs='cd ~/robotica_ws && source install/setup.bash'
# <<< robotica <<<
EOF
    ok ".bashrc: entorno ROS escrito (bloque unico)"
}

for s in robot-bringup.service robot_eyes.service robot-panel.service; do
    sudo install -m 0644 "${DEPLOY_DIR}/systemd/${s}" "/etc/systemd/system/${s}"
done
sudo systemctl daemon-reload
sudo systemctl enable robot-bringup.service robot_eyes.service robot-panel.service
# Linger: sin el, systemd-logind (RemoveIPC=yes) borra la memoria compartida y los
# semaforos de mimavi al cerrar su ultima sesion (p. ej. al salir de ssh), y los
# servicios del robot, que corren como mimavi, se quedan sin ellos (audio ALSA, DDS).
sudo loginctl enable-linger "${ROBOT_USER}"
ok "Servicios instalados y habilitados (arrancaran tras compilar/reiniciar)"

# --------------------------------------------------------------------------- #
# 11. Secretos (la clave real NUNCA va al repo)
# --------------------------------------------------------------------------- #
paso "Secretos: clave de Gemini"
GEMINI_DST="/etc/systemd/system/robot_eyes.service.d/gemini.conf"
if [ -f "${GEMINI_DST}" ]; then
    ok "Ya existe ${GEMINI_DST} (no se toca)"
else
    sudo install -d -m 0755 /etc/systemd/system/robot_eyes.service.d
    sudo install -m 0600 -o root -g root \
        "${DEPLOY_DIR}/systemd/robot_eyes.service.d/gemini.conf.template" "${GEMINI_DST}"
    sudo systemctl daemon-reload
    echo
    echo "${C_YEL}################################################################${C_RST}"
    echo "${C_YEL}# RECORDATORIO PARA VICTOR: falta la CLAVE DE GEMINI.            #${C_RST}"
    echo "${C_YEL}# Crea una clave NUEVA (la anterior se considera comprometida)  #${C_RST}"
    echo "${C_YEL}# y pegala TU en:                                                #${C_RST}"
    echo "${C_YEL}#   sudo nano ${GEMINI_DST}  #${C_RST}"
    echo "${C_YEL}# (sustituye PON_AQUI_TU_CLAVE) y despues:                       #${C_RST}"
    echo "${C_YEL}#   sudo systemctl daemon-reload && sudo systemctl restart robot_eyes #${C_RST}"
    echo "${C_YEL}# Sin clave, la voz funciona solo con reglas locales (sin LLM). #${C_RST}"
    echo "${C_YEL}################################################################${C_RST}"
fi

# --------------------------------------------------------------------------- #
# 12. Compilacion del workspace (swap TEMPORAL, -j1)
# --------------------------------------------------------------------------- #
paso "Compilacion del workspace (swap temporal + un solo trabajo)"
SWAP_TEMP_ACTIVO=0
quitar_swap_temporal() {
    if [ "${SWAP_TEMP_ACTIVO}" -eq 1 ] || [ -e "${SWAP_TEMP}" ]; then
        sudo swapoff "${SWAP_TEMP}" 2>/dev/null || true
        sudo rm -f "${SWAP_TEMP}"
        SWAP_TEMP_ACTIVO=0
        info "Swap temporal eliminado"
    fi
}
trap 'quitar_swap_temporal; kill "${SUDO_KEEPALIVE_PID}" 2>/dev/null || true' EXIT

if [ "${HACER_BUILD}" -eq 0 ]; then
    aviso "--sin-build: no se compila el workspace"
else
    # Compilar C++ (rclcpp) en el Pi de 2 GB sin swap lo CONGELA por OOM.
    sudo systemctl stop robot-bringup.service robot_eyes.service 2>/dev/null || true
    quitar_swap_temporal            # por si quedo uno de una ejecucion anterior
    info "Creando swap temporal de ${SWAP_TEMP_MB} MiB en ${SWAP_TEMP} (se borra al acabar)"
    sudo fallocate -l "${SWAP_TEMP_MB}M" "${SWAP_TEMP}" \
        || sudo dd if=/dev/zero of="${SWAP_TEMP}" bs=1M count="${SWAP_TEMP_MB}" status=none
    sudo chmod 600 "${SWAP_TEMP}"
    sudo mkswap "${SWAP_TEMP}" >/dev/null
    sudo swapon -p 10 "${SWAP_TEMP}"
    SWAP_TEMP_ACTIVO=1

    set +u    # los setup.bash de ROS usan variables sin definir
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    # rf2o_laser_odometry (vendorizado) esta DESCARTADO (no esta en ningun launch)
    # y es C++ pesado: no se compila.
    ( cd "${WS_DIR}" && \
      MAKEFLAGS=-j1 nice -n 10 colcon build --symlink-install \
          --parallel-workers 1 --executor sequential \
          --packages-skip rf2o_laser_odometry )
    ok "Workspace compilado (${WS_DIR}/install)"
    quitar_swap_temporal
fi

# --------------------------------------------------------------------------- #
# 13. Mapas (no estan en el repo) y comprobacion final
# --------------------------------------------------------------------------- #
paso "Mapas y comprobacion final"
if [ -n "${MAPAS_ORIGEN}" ]; then
    [ -d "${MAPAS_ORIGEN}" ] || fallo "--mapas: no existe la carpeta ${MAPAS_ORIGEN}"
    mkdir -p "${ROBOT_HOME}/maps"
    n=0
    for f in "${MAPAS_ORIGEN}"/*.pgm "${MAPAS_ORIGEN}"/*.yaml; do
        [ -e "$f" ] || continue
        cmp -s "$f" "${ROBOT_HOME}/maps/$(basename "$f")" 2>/dev/null \
            || { cp -f "$f" "${ROBOT_HOME}/maps/"; n=$((n + 1)); }
    done
    ok "Mapas copiados a ${ROBOT_HOME}/maps (${n} ficheros nuevos/cambiados)"
fi
# Mapa activo de navegacion: el MISMO mecanismo que el panel (set_active_map):
# ~/robot_map contiene la ruta al .yaml; robot_start.sh lo lee en modo navigation.
if [ -f "${ROBOT_HOME}/maps/casa_final.yaml" ]; then
    echo "${ROBOT_HOME}/maps/casa_final.yaml" > "${ROBOT_HOME}/robot_map"
    ok "Mapa activo de navegacion: ${ROBOT_HOME}/maps/casa_final.yaml"
else
    aviso "No hay ${ROBOT_HOME}/maps/casa_final.yaml: sin mapa no hay navegacion (el mapeo funciona igual)."
    aviso "Copialo con:  ./deploy/install.sh --mapas <carpeta>  (o desde el panel :8080)"
fi

if [ "${REINICIO_NECESARIO}" -eq 0 ]; then
    info "No hace falta reiniciar: arranco los servicios"
    sudo systemctl start robot-panel.service robot-bringup.service || true
    sleep 30   # margen para que arranquen LIDAR/RRC/EKF antes de comprobar
fi

echo
info "Ejecutando deploy/check.sh (informe de salud)..."
set +e
"${DEPLOY_DIR}/check.sh"
CHECK_RC=$?
set -e

echo
if [ "${REINICIO_NECESARIO}" -eq 1 ]; then
    echo "${C_YEL}=== FALTA REINICIAR ===${C_RST}"
    echo "Hubo cambios en config.txt / kernel / zram. Ejecuta:  sudo reboot"
    echo "Tras reiniciar, los servicios arrancan solos; luego:  ~/robotica_ws/deploy/check.sh"
    echo "(los FALLO de ahora de servicios/dispositivos pueden ser normales hasta reiniciar)."
elif [ "${CHECK_RC}" -ne 0 ]; then
    aviso "check.sh encontro fallos criticos (codigo ${CHECK_RC}). Revisa el informe de arriba."
else
    ok "Instalacion completa y comprobada."
fi
echo "Recuerda: clave de Gemini (paso 11) y modelos/mapas si faltaban. Log: ${LOG_FILE}"
exit 0

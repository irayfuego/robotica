#!/usr/bin/env bash
# Compila paquetes del workspace en la Pi de 2 GB sin congelarla.
#
# Compilar C++ (rclcpp) con solo la zram (~0,9 GB) deja la Pi sin memoria y
# se cuelga (pasó el 2026-12-16 con m1ct_d2). Este script hace lo mismo que
# install.sh: para el robot, añade 2 GB de swap TEMPORAL en disco, compila con
# un solo proceso y, pase lo que pase, quita el swap y vuelve a arrancar lo
# que estaba en marcha.
#
# Uso en la Pi (pide la contraseña de sudo una vez):
#   bash ~/robotica_ws/deploy/scripts/compilar_seguro.sh m1ct_d2 [otros paquetes]
# Registro: ~/compilar.log
set -euo pipefail

WS="${HOME}/robotica_ws"
SWAP=/var/swap-colcon.img
LOG="${HOME}/compilar.log"
SERVICIOS=(robot-bringup robot_eyes)

[ $# -ge 1 ] || { echo "Uso: $0 paquete [paquete...]"; exit 2; }
exec > >(tee -a "${LOG}") 2>&1
echo "=== $(date '+%F %T') compilar_seguro.sh $*"

sudo -v
# Mantener vivo sudo durante la compilación (puede durar más de 15 min).
( while sleep 60; do sudo -n true 2>/dev/null || exit; done ) &
KEEPALIVE=$!

activos=()
for s in "${SERVICIOS[@]}"; do
    if systemctl is-active --quiet "$s"; then activos+=("$s"); fi
done

limpia() {
    kill "${KEEPALIVE}" 2>/dev/null || true
    if swapon --show=NAME --noheadings 2>/dev/null | grep -qx "${SWAP}"; then
        sudo swapoff "${SWAP}" || true
    fi
    sudo rm -f "${SWAP}"
    if [ "${#activos[@]}" -gt 0 ]; then
        echo "Arrancando de nuevo: ${activos[*]}"
        sudo systemctl start "${activos[@]}" || true
    fi
    echo "=== $(date '+%F %T') fin"
}
trap limpia EXIT

if [ "${#activos[@]}" -gt 0 ]; then
    echo "Parando: ${activos[*]}"
    sudo systemctl stop "${activos[@]}"
fi

if ! swapon --show=NAME --noheadings | grep -qx "${SWAP}"; then
    echo "Creando swap temporal de 2 GB en ${SWAP}"
    sudo fallocate -l 2048M "${SWAP}" \
        || sudo dd if=/dev/zero of="${SWAP}" bs=1M count=2048 status=none
    sudo chmod 600 "${SWAP}"
    sudo mkswap "${SWAP}" >/dev/null
    sudo swapon -p 10 "${SWAP}"
fi
free -m

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
cd "${WS}"
MAKEFLAGS=-j1 nice -n 10 colcon build --symlink-install \
    --parallel-workers 1 --executor sequential --packages-select "$@"
echo "COMPILACION_OK"

#!/bin/bash
# Cambia la clave de la wifi del robot sin mostrarla ni dejarla en el historial.
# La guarda cifrada (PSK de 64 hex calculada con wpa_passphrase) en
# /etc/netplan/90-robot-wifi.yaml, que se superpone a 50-cloud-init.yaml.
# Uso, en la Pi:  bash ~/wifi_clave.sh NOMBRE_DE_LA_WIFI
set -euo pipefail
SSID="${1:?Uso: bash ~/wifi_clave.sh NOMBRE_DE_LA_WIFI}"
IFS= read -rsp "Clave de la wifi '$SSID' (no se ve al escribir): " K; echo
if [ ${#K} -lt 8 ] || [ ${#K} -gt 63 ]; then
    unset K; echo "La clave debe tener entre 8 y 63 caracteres." >&2; exit 1
fi
PSK=$(printf '%s\n' "$K" | wpa_passphrase "$SSID" | sed -n 's/^[[:space:]]*psk=\([0-9a-f]\{64\}\)$/\1/p')
unset K
[ ${#PSK} -eq 64 ] || { echo "No pude calcular la clave cifrada." >&2; exit 1; }
sudo netplan set --origin-hint 90-robot-wifi "wifis.wlan0.access-points.${SSID}.auth.password=${PSK}"
unset PSK
sudo chmod 600 /etc/netplan/90-robot-wifi.yaml
sudo netplan generate
sudo systemctl restart netplan-wpa-wlan0.service
echo "Clave guardada. Probando la conexion (hasta 45 s)..."
st=""
for i in $(seq 1 45); do
    st=$(sudo wpa_cli -i wlan0 status 2>/dev/null | sed -n 's/^wpa_state=//p')
    [ "$st" = COMPLETED ] && break
    sleep 1
done
if [ "$st" = COMPLETED ]; then
    sleep 6
    echo "CONECTADO a $SSID. Direccion: $(ip -4 -br addr show wlan0 | awk '{print $3}')"
else
    echo "NO conecta todavia (estado: $st). Avisa a Claude."
fi

#!/bin/bash
# Cambia la clave de la wifi del robot sin mostrarla ni dejarla en el historial.
# Escribe /etc/netplan/90-robot-wifi.yaml con el bloque auth completo
# (key-management psk + PSK de 64 hex calculada con wpa_passphrase). Ese bloque
# sustituye al de 50-cloud-init.yaml: netplan no mezcla los campos de auth.
# Uso, en la Pi:  bash ~/wifi_clave.sh NOMBRE_DE_LA_WIFI
set -eu
SSID="${1:?Uso: bash ~/wifi_clave.sh NOMBRE_DE_LA_WIFI}"
IFS= read -rsp "Clave de la wifi '$SSID' (no se ve al escribir): " K; echo
if [ ${#K} -lt 8 ] || [ ${#K} -gt 63 ]; then
    unset K; echo "La clave debe tener entre 8 y 63 caracteres." >&2; exit 1
fi
PSK=$(printf '%s\n' "$K" | wpa_passphrase "$SSID" 2>/dev/null | sed -n 's/^[[:space:]]*psk=\([0-9a-f]\{64\}\)$/\1/p' || true)
unset K
[ ${#PSK} -eq 64 ] || { echo "No pude calcular la clave cifrada." >&2; exit 1; }
DEST=/etc/netplan/90-robot-wifi.yaml
sudo install -m 600 -o root -g root /dev/null "$DEST"
sudo tee "$DEST" >/dev/null <<EOT
network:
  version: 2
  wifis:
    wlan0:
      optional: true
      dhcp4: true
      regulatory-domain: "ES"
      access-points:
        "${SSID}":
          auth:
            key-management: "psk"
            password: "${PSK}"
EOT
unset PSK
sudo netplan generate
if [ "$(sudo grep -cE '^[[:space:]]*psk=[0-9a-f]{64}$' /run/netplan/wpa-wlan0.conf || true)" != 1 ]; then
    echo "La configuracion generada no tiene la clave en el formato esperado. Avisa a Claude." >&2; exit 1
fi
sudo systemctl restart netplan-wpa-wlan0.service
echo "Clave guardada. Probando la conexion (hasta 45 s)..."
st=""
for i in $(seq 1 45); do
    sleep 1
    st=$(sudo wpa_cli -i wlan0 status 2>/dev/null | sed -n 's/^wpa_state=//p' || true)
    [ "$st" = COMPLETED ] && break
done
if [ "$st" = COMPLETED ]; then
    sleep 6
    echo "CONECTADO a $SSID. Direccion: $(ip -4 -br addr show wlan0 | awk '{print $3}')"
else
    echo "NO conecta todavia (estado: ${st:-desconocido}). Avisa a Claude."
fi

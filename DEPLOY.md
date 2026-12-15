# Despliegue / recuperación ante desastre

Cómo volver a montar el robot **desde una microSD en blanco** (o una Raspberry Pi
nueva), partiendo solo de este repositorio de GitHub. Todo lo que hay que instalar
lo hace **un único comando**: `deploy/install.sh`.

> ## Regla de oro
> **En el Pi no se cambia nada que no esté antes en el repositorio.** Cualquier
> paquete, ajuste, servicio o fichero que haga falta se añade primero a
> `deploy/` (o al código) en git y de ahí llega al Pi. Si algo se toca "a mano"
> en el Pi, se pierde con la próxima microSD muerta: así se perdió todo el
> 15-dic-2026 (Nav2, SLAM, Piper, etc. se habían instalado a mano y los scripts
> no los incluían).

> Suposiciones: usuario `mimavi`, repo clonado en `/home/mimavi/robotica_ws`
> (los servicios y scripts tienen esa ruta absoluta).

Lo que **no** está en git (por seguridad o tamaño) y se explica en la Parte C:
la **clave de Gemini**, los **mapas de la casa**, y los **modelos** (Vosk y Piper;
`install.sh` los descarga solo).

---

## Parte A — Pasos de Víctor (en el PC, con la microSD)

1. Abre **Raspberry Pi Imager**.
2. *Dispositivo*: Raspberry Pi 4. *Sistema operativo*: **Other general-purpose OS →
   Ubuntu → Ubuntu Server 24.04 LTS (64-bit)**. *Almacenamiento*: la microSD.
3. Pulsa **Siguiente → Editar ajustes** (*OS customisation*):
   - **Nombre de host**: el que quieras (p. ej. `mimavi`).
   - **Usuario**: `mimavi` y **tu contraseña** (no la pongas en ningún fichero del repo).
   - **Wi-Fi**: tu red (SSID y contraseña) y el país (ES).
   - **Zona horaria / teclado**: Europe/Madrid, es.
   - Pestaña **Servicios**: activa **SSH** → **Permitir solo autenticación con clave
     pública**. Imager suele rellenar la caja con tu `~/.ssh/id_rsa.pub`; si está
     vacía, pega tu clave pública (la que acaba en `.pub`, **nunca** la privada).
4. Guarda, **escribe** la tarjeta, mete la microSD en el Pi y enciéndelo. Espera ~3-5
   minutos (el primer arranque configura la red y las claves SSH).
5. Averigua su IP (router, o `ping <hostname>.local`). Antes era `192.168.1.233`.
6. Conecta: `ssh mimavi@<ip>`.

## Parte B — Instalación (en el Pi, por SSH)

```bash
sudo apt-get update && sudo apt-get install -y git      # por si la imagen no lo trae
git clone https://github.com/irayfuego/robotica.git ~/robotica_ws
cd ~/robotica_ws

# (Opcional) si ya has copiado los mapas al Pi, pásalos con --mapas:
#   scp -r mapas_recuperados mimavi@<ip>:~/       (desde el PC)
./deploy/install.sh --mapas ~/mapas_recuperados
# o sin mapas:  ./deploy/install.sh
```

> Para una rama concreta (p. ej. antes de fusionar `reinstalacion` en `main`):
> `git clone -b reinstalacion https://github.com/irayfuego/robotica.git ~/robotica_ws`.

`install.sh` es **idempotente** (se puede relanzar si se corta) y deja un log en
`~/install_robot.log`. Tarda **bastante** (descargas + compilar C++ con un solo
trabajo: del orden de 30-60 min en el Pi 4 de 2 GB). Lo que hace, en orden:

1. Comprobaciones previas (Ubuntu 24.04, arm64, Raspberry Pi, no root, hora, Internet).
2. `apt update` + `apt full-upgrade` (todo de golpe antes de instalar nada).
3. Fuente apt oficial de ROS 2 Jazzy (paquete `ros2-apt-source`).
4. **Todos** los paquetes apt en **una sola transacción** (ROS base, Nav2, SLAM Toolbox,
   robot_localization, joy_linux, twist_mux, laser_filters, foxglove_bridge, audio,
   zram…). Una instalación parcial rompió antes el EKF y Nav2 (ABI de
   `diagnostic_updater`): por eso van juntos y tras el `full-upgrade`.
5. Dependencias Python por pip (`vosk`, `piper-tts`, `RPi.GPIO`; respaldo `spidev`/`smbus2`).
6. Modelos: **Vosk** `small-es-0.42` → `~/vosk-model-es`; **Piper** `es_ES-davefx-medium` y
   `es_ES-sharvard-medium` (+ `.onnx.json`) → `~/piper-voices/`, con verificación de tamaño y sha256.
7. **zram** (~1 GB, zstd) en lugar de swap en la SD; se borra cualquier `/swapfile`
   permanente y su línea de `fstab`; journald limitado a 64 MB; `noatime` en `/`.
8. `/boot/firmware/config.txt`: copia de seguridad + añadir lo de
   `deploy/boot-config-snippet.txt` (I2C, SPI, USB host, KMS, audio I2S) sin duplicar.
9. Grupos del usuario, regla **udev** del LIDAR (`/dev/sc_mini`), `sudoers` mínimo.
10. Scripts a `~`, `.bashrc` con el entorno ROS y **servicios systemd** instalados y
    habilitados (`robot-bringup`, `robot_eyes`, `robot-panel`).
    Nota: el descubrimiento ROS 2 está limitado al Pi a propósito (`ROS_DOMAIN_ID=0`,
    `ROS_STATIC_PEERS=127.0.0.1` y el perfil Fast DDS `deploy/config/fastdds_local.xml` vía
    `FASTRTPS_DEFAULT_PROFILES_FILE`: solo UDP en 127.0.0.1, sin memoria compartida (logind la borra al cerrar sesión) y sin anunciar las IP de
    eth0/wlan0, así el descubrimiento sobrevive a que las interfaces suban o bajen). **No** definir
    `ROS_AUTOMATIC_DISCOVERY_RANGE`: rmw añade sus propios transportes y anula el perfil;
    un PC con ROS no vería el robot, pero Foxglove funciona por el websocket de `foxglove_bridge`.
11. Plantilla de la clave de Gemini (ver Parte C).
12. **Compilación**: swap **temporal** de 2 GB → `colcon build` con `MAKEFLAGS=-j1`
    y un solo worker → se borra el swap. (`rf2o_laser_odometry` se omite: está descartado.)
13. Mapas (si se pasó `--mapas`) y mapa activo `casa_final`; `deploy/check.sh` final.

Al terminar, si pide **reiniciar** (cambios en `config.txt`, kernel nuevo, zram):

```bash
sudo reboot
# ...tras reiniciar, por SSH:
~/robotica_ws/deploy/check.sh
```

`check.sh` imprime una línea OK/FALLO por comprobación (servicios, `get_throttled`,
memoria, zram, `/dev/ttyACM0`, LIDAR, mando, nodos ROS y tasas de `/scan`, `/odom`,
`/imu/data_raw`, `/joy`) y sale con código ≠ 0 si falla algo crítico.

## Parte C — Secretos y modelos que NO están en git

**Clave de Gemini** (comandos de voz por LLM). Ponla **tú**, a mano, en el Pi:
```bash
sudo nano /etc/systemd/system/robot_eyes.service.d/gemini.conf   # sustituir PON_AQUI_TU_CLAVE
sudo systemctl daemon-reload && sudo systemctl restart robot_eyes
```
`install.sh` crea el fichero desde la plantilla `deploy/systemd/robot_eyes.service.d/gemini.conf.template`
(sin clave) y te lo recuerda. **Crea una clave NUEVA** en Google AI Studio; no reutilices
la anterior. Sin clave, la voz funciona con reglas locales (sin LLM). Nunca subas la clave a git.

**Mapas de la casa** (`casa_final`, `casa_limpia`; no están en el repo, que es público).
Se pasan con `--mapas <carpeta>` a `install.sh` (copia `*.pgm`/`*.yaml` a `~/maps` y
escribe `~/robot_map` con `casa_final.yaml`, el mismo mecanismo que usa el panel), o
se suben luego desde el panel (`http://<ip>:8080`) o con `scp`. Para activar otro mapa:
panel → *Mapas → activo*, o `echo /home/mimavi/maps/<mapa>.yaml > ~/robot_map`.

**Modelos** (los baja `install.sh`; si faltara Internet, a mano):

| Modelo | URL | Destino |
|---|---|---|
| Vosk español pequeño (~40 MB) | `https://alphacephei.com/vosk/models/vosk-model-small-es-0.42.zip` | descomprimir y renombrar a `~/vosk-model-es` |
| Piper `es_ES-davefx-medium` (voz normal) | `https://huggingface.co/rhasspy/piper-voices/resolve/main/es/es_ES/davefx/medium/es_ES-davefx-medium.onnx` (+ `.onnx.json`) | `~/piper-voices/` |
| Piper `es_ES-sharvard-medium` (modo Furby) | misma ruta con `sharvard` en lugar de `davefx` | `~/piper-voices/` |

(Rutas esperadas por `src/robot_eyes/config/robot_eyes_params.yaml`.)

**HuskyLens 2** (opcional): expone su propio MCP (HTTP+SSE, puerto 3000) en `192.168.1.32`
y se accede con SSH root sin contraseña desde el Pi. Eso es **configuración de la cámara**,
no del Pi: no se reinstala aquí. El audio y el micro del robot son ahora los I2S del propio Pi.

---

## Comprobación y operación

```bash
~/robotica_ws/deploy/check.sh                  # informe de salud (OK/FALLO)
systemctl status robot-bringup robot_eyes robot-panel
journalctl -u robot-bringup -f                 # y /tmp/robot_bringup.log
```
Panel web: `http://<ip>:8080`. Para mapear/navegar, ver el **README.md** (secciones 5 y 6).

Cambiar de modo (mapping / navigation / full) se hace desde el panel o con
`echo navigation > ~/robot_mode && sudo systemctl restart robot-bringup`.

⚠️ **Nunca ejecutes `deploy/scripts/setup_workspace.sh` sobre el repo clonado**: fue el
*bootstrap original* y SOBREESCRIBIRÍA el código actual con versiones antiguas. Y
`deploy/scripts/setup_ros2_jazzy.sh` está **obsoleto** (le faltan Nav2, SLAM, etc.): usa
`install.sh`. Se conservan solo como referencia histórica.

⚠️ **No compiles C++ en el Pi sin swap** (se congela por OOM). Para recompilar el
LIDAR usa `~/build_lidar.sh` (swap temporal automático). No dejes swap permanente en la SD.

---

## Contenido de `deploy/`

```
deploy/
├── install.sh                 # REINSTALACION COMPLETA (un comando); idempotente
├── check.sh                   # informe de salud OK/FALLO (exit != 0 si falla algo critico)
├── boot-config-snippet.txt    # opciones de /boot/firmware/config.txt (I2C, SPI, KMS, audio I2S)
├── scripts/                   # copias canonicas de los scripts del HOME
│   ├── robot_start.sh         # bringup segun ~/robot_mode (mapping|navigation|full)
│   ├── robot_motors.sh        # bringup ligero (solo motores)
│   ├── robot_test.sh          # bringup de prueba del LIDAR
│   ├── build_lidar.sh         # compila el LIDAR (C++) con swap TEMPORAL
│   ├── robot_panel.py         # panel web (puerto 8080)
│   ├── panel_pub.py, joy_test.py, motor_twitch.py   # ayudantes del panel
│   ├── setup_ros2_jazzy.sh    # OBSOLETO (usar install.sh)
│   └── setup_workspace.sh     # BOOTSTRAP ORIGINAL; NO ejecutar sobre el repo
├── systemd/
│   ├── robot-bringup.service, robot_eyes.service, robot-panel.service
│   └── robot_eyes.service.d/gemini.conf.template   # plantilla SIN la clave
├── sudoers/robot-mimavi       # sudo sin password solo para systemctl/shutdown/reboot
└── udev/sc_mini.rules         # symlink /dev/sc_mini para el LIDAR (CH340)
```

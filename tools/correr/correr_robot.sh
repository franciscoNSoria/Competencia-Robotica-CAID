#!/usr/bin/env bash
# Todo en una ventana de Terminator: ROBOT (calibrar + launch) arriba, GRABACIÓN y COMANDOS
# abajo. RViz y Brazo PRO (con la cámara) se abren aparte: acomodalas con Super+← / Super+→.
#
#   tools/correr/correr_robot.sh          brazo a mano (SEGUIR en Brazo PRO)
#   tools/correr/correr_robot.sh auto     AGARRE AUTOMÁTICO (por visión si hay muestras; pose "entrega")
set -e
AQUI=$(cd "$(dirname "$0")" && pwd)
AUTO=false
[ "${1:-}" = auto ] && AUTO=true
CONF=$(mktemp --suffix=.terminator)
RC="$AQUI/caid_bashrc.sh"
panel() { echo "env CAID_PANEL=$1 CAID_AUTO=$AUTO bash --rcfile $RC -i"; }
cat > "$CONF" <<FIN
[global_config]
  suppress_multiple_term_dialog = True
[keybindings]
[profiles]
  [[default]]
    scrollback_lines = 5000
[layouts]
  [[caid]]
    [[[ventana]]]
      type = Window
      parent = ""
      size = 1100, 750
      title = CAID robot
    [[[v]]]
      type = VPaned
      parent = ventana
      order = 0
      ratio = 0.62
    [[[robot]]]
      type = Terminal
      parent = v
      order = 0
      title = ROBOT
      command = $(panel robot)
    [[[h]]]
      type = HPaned
      parent = v
      order = 1
      ratio = 0.5
    [[[grabar]]]
      type = Terminal
      parent = h
      order = 0
      title = GRABACION
      command = $(panel grabar)
    [[[comandos]]]
      type = Terminal
      parent = h
      order = 1
      title = COMANDOS
      command = $(panel comandos)
[plugins]
FIN
exec terminator -u -g "$CONF" -l caid

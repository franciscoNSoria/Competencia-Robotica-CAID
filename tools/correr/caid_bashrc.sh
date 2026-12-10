# Entorno de cada panel de correr_robot.sh (bash --rcfile). CAID_PANEL dice qué hace este panel.
[ -f ~/.bashrc ] && source ~/.bashrc
CAID=~/Competencia-Robotica-CAID
source /opt/ros/jazzy/setup.bash
source $CAID/ros2_ws/install/setup.bash
export PYTHONPATH=$HOME/ov-ros/lib/python3.12/site-packages:$PYTHONPATH
cd $CAID/ros2_ws

calibrar() { python3 $CAID/tools/correr/calibrar_imu.py "$@"; }
lanzar() {
    local extra=()
    if [ "${CAID_AUTO:-false}" = true ]; then
        extra=(espera_carga:=0.0 espera_entrega:=0.0 panel:=true brazo_auto:=true)
    else
        extra=(espera_carga:=0.0 panel:=true)
    fi
    ros2 launch caid_bringup robot_real.launch.xml ver_rviz:=true "${extra[@]}" "$@"
}
grabar() { python3 $CAID/tools/correr/registrar_rumbo.py grabar; }
arrancar() { ros2 topic pub --once /robot/arrancar std_msgs/msg/Empty >/dev/null && echo 'ARRANCÓ'; }
parar() { ros2 topic pub --once /robot/parar std_msgs/msg/Empty >/dev/null && echo 'PARADO'; }
seguir() { ros2 topic pub --once /carga/listo std_msgs/msg/Empty >/dev/null && echo 'SEGUIR enviado'; }
ayuda() {
    echo "  arrancar   el robot sale          parar     frena los motores"
    echo "  seguir     igual que SEGUIR       calibrar  IMU (solo con el launch cerrado)"
    echo "  lanzar     el launch otra vez     grabar    la grabación otra vez"
}

case "$CAID_PANEL" in
robot)
    echo "=== ROBOT (brazo automático: ${CAID_AUTO:-false}) ==="
    echo "Poné el robot QUIETO en la salida."
    read -r -p "Enter = calibrar el IMU y lanzar (Ctrl+C = nada) " && calibrar && lanzar
    echo; echo "(lanzar = de nuevo; Ctrl+C corta el launch)"
    ;;
grabar)
    echo "=== GRABACIÓN (Ctrl+C la guarda en ~/caid_datos/rumbo) ==="
    read -r -p "Enter cuando el launch esté andando " && grabar
    echo; echo "(grabar = otra vez)"
    ;;
comandos)
    echo "=== COMANDOS ==="
    ayuda
    echo "Cuando todo esté listo: arrancar"
    ;;
esac

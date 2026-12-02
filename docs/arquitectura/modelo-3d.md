# Modelo 3D del robot (`caid_description`)

Descripción del robot en xacro/URDF. Es el insumo de TF, RViz y Gazebo.

## De dónde salen las medidas

Todas las cotas están en [`hardware/cad/dimensions.yaml`](../../hardware/cad/dimensions.yaml), en milímetros, y
salen del ensamblado de Fusion 360 (`hardware/cad/ensamblado/Robot_armadillo_armado.stl`). El modelo las lee con
`xacro.load_yaml` y las pasa a metros. Las mallas y las cotas del brazo (CAD v5) salen de `tools/meshes/importar_brazo_v5.py`,
que lee el URDF y los STL exportados de Fusion y escribe una malla por eslabón (el exportador deja un árbol inválido y por eso no se usa tal cual).

## Convenciones

- Estándar REP-103: x adelante, y a la izquierda, z arriba.
- `base_footprint` está en el piso. `base_link` está en el centro de la placa de arriba, sobre su cara superior,
  a 0,1085 m del piso.
- En el Fusion el frente del robot es −x. El marco del brazo conserva esa orientación (giro de 180° sobre z).

## Árbol de links y articulaciones

```
base_footprint
└── base_link
    ├── wheel_fl_link, wheel_fr_link, wheel_rl_link, wheel_rr_link   (continuous, eje y)
    ├── us_front, us_left, us_right                                  (fixed; el eje x apunta hacia donde mira)
    ├── camera_pan_link  (camera_pan_joint, revolute, eje z, ±90°)
    │   └── camera_link
    │       └── camera_optical_frame                                 (z hacia adelante, REP-103)
    └── arm_base_link  (arm_mount_joint, fixed)
        └── arm_turret_link  (arm_yaw_joint, eje +z, ±100°; + = izquierda)
            └── arm_upper_link  (arm_shoulder_joint, eje +y, -85° a +80°; + = se inclina hacia adelante)
                └── arm_forearm_link  (arm_elbow_joint, eje +y, -130° a +50°; + = el antebrazo baja)
                    ├── arm_claw_a_link  (arm_claw_a_joint, eje -z, 0 a 85°; + = abre)
                    ├── arm_claw_b_link  (arm_claw_b_joint, eje -z, -85° a 0, imita a la garra a con signo contrario)
                    └── gripper_tcp                                  (fixed; punta de la pinza cerrada)
```

## Posiciones principales (respecto de `base_link`)

| Elemento | x (mm) | y (mm) | z (mm) |
|---|---|---|---|
| Ruedas delanteras | +58,5 | ±65,5 | −75 |
| Ruedas traseras | −62,5 | ±65,5 | −75 |
| `us_front` (mira a +x) | 139,9 | 0 | −28,5 |
| `us_left` / `us_right` (miran a ±y) | 96,0 | ±81,5 | −34,75 |
| Eje de giro de la cámara | 94,0 | 0 | 0 |
| Eje de giro del brazo | 8,4 | 0,5 | 0 |

Ruedas: radio 33,5 mm y ancho 25 mm.

## El brazo (CAD v5)

Dos eslabones con servos directos (el servo del codo va sobre el brazo principal: **no hay paralelogramo ni muñeca**, así que
la inclinación de la pinza es hombro + codo) y una pinza de dos garras con engranajes. Con todos los ángulos en 0 el brazo está
en **reposo**: mirando al frente, brazo principal vertical, antebrazo horizontal y pinza cerrada. En Fusion el reposo de la base
es −180° y los topes −280° y −80°: en el modelo, 0° y ±100°. Alturas sobre la placa de arriba: hombro 66,6 mm, codo 146,5 mm;
brazo principal 80 mm, antebrazo 143 mm.

El hombro usa el sentido contrario al del exportador (allá + es hacia atrás, y −80° a +85°); acá + es hacia adelante, como el
codo, con el mismo rango físico. Los ángulos se comprobaron en RViz (01/12); falta confirmar el sentido con el robot real.

## Cómo verlo

```bash
cd ros2_ws && colcon build --symlink-install --packages-select caid_description
source install/setup.bash
ros2 launch caid_description display.launch.py
```

El argumento `arm` del xacro elige el brazo: `arm:=actuated` (por defecto), `arm:=fixed` (rígido) o `arm:=none`.
Pruebas: `colcon test --packages-select caid_description` (comprueban el árbol y que `check_urdf` pase).

## Provisorio y pendiente

- Masas, inercias y límites de las articulaciones del brazo son **provisorios**; los calibra la tarea MAN-01 con el
  robot real.
- Las **garras** giran sobre ejes verticales ubicados con los datos del exportador; los engranajes que las acoplan no se modelan
  (la garra b imita a la a por `mimic`, que Gazebo no soporta: en la simulación se le manda la orden opuesta a `/sim/arm/claw_b/cmd`).
- El brazo tiene **cajas de colisión** (una por pieza; los dedos de las garras, en tramos), generadas por `tools/meshes/colisiones_brazo_v5.py`. Entre los eslabones del mismo robot no chocan (`self_collide` apagado); sí con cubo, columna y paredes. Las garras tienen fricción 1,5 en Gazebo.
- La relación entre los **grados nominales de los servos y los ángulos de estas articulaciones** (la calibración del brazo
  anterior, con paralelogramo, ya no vale) hay que medirla en el robot real.
- **Alcance a la altura de los cubos**: los cubos apoyan a la altura del 2.º piso (108,5 mm del piso), con el centro a 10 mm
  sobre la placa de arriba. La punta llega de ~70 a ~200 mm del eje del brazo a esa altura, **siempre con la pinza inclinada hacia
  abajo** (~65° de cerca y ~25° de lejos): con la pinza horizontal no llega (queda a ~245 mm de altura). La navegación frena con el
  cubo a 205 mm del eje (`alcance_brazo`): coincide con el máximo del brazo, sin margen.
- **Agarre simulado** (Gazebo, con colisiones; `tools/brazo/`): con la punta a 18 mm sobre la placa, el brazo levanta el cubo desde
  150 hasta 200 mm del eje y con el cubo corrido hasta ±40 mm de costado; tolera que el cubo esté girado hasta 40° y falla a 45°
  (le presenta una esquina a la pinza). Desde 120 mm no agarra (con la pinza a 52° los dedos chocan). Con la torre real (cilindro de ~26 mm, un poco más ancho que el cubo) agarra de 150 a 190 mm en 22 de 24 intentos (cubo corrido ±30 mm y girado 0° y 30°) y desde 140 mm en 4 de 6. Los ángulos medidos en fotos de perfil de tres agarres del robot real (02/12) coinciden con la cinemática del modelo (pinza 26° a 203 mm y 38° a 181 mm; ver `tools/brazo/README.md`).

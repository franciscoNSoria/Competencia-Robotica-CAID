# Brazo v5: planificador de agarre y prueba en Gazebo

El objetivo: que el robot pueda agarrar el cubo **aunque frene de costado o corrido**: tiene que apuntar, estirarse y agarrar. Acá vive
el cerebro geométrico y la prueba física. La cámara (dónde está el cubo) y el aprendizaje con el robot real se suman encima.

| Archivo | Qué es |
|---|---|
| `planificador_agarre.py` | Dado el centro del cubo en `base_link` (mm), calcula el giro de la base, el hombro, el codo y la apertura de las garras. Sin ROS |
| `test_planificador_agarre.py` | Pruebas del planificador (`python3 -m pytest tools/brazo`) |
| `prueba_agarre_sim.py` | Pone el cubo en muchas posiciones en Gazebo, ejecuta el plan y mide con la física si lo levanta |
| `pose_desde_foto.py` | Estima los ángulos reales del brazo y dónde quedaba la punta a partir de una foto de perfil del robot real |
| `../../ros2_ws/src/caid_gazebo/scripts/gen_practica_brazo.py` | Genera el mundo de práctica: piso, torre cilíndrica de 108,5 mm de alto y cubo de 20 mm |

## Cómo piensa el brazo

- Los ángulos son los de las **articulaciones del modelo** (cero = reposo), no los de los servos. La conversión servo ↔ articulación se mide con
  el robot real y entra como última capa; todo lo demás se resuelve en grados de articulación.
- La base gira y apunta el plano del brazo hacia el cubo; dentro de ese plano hay un 2R (hombro y codo). Como **no hay muñeca**, la
  inclinación de la pinza es hombro + codo y **sale de la geometría**: ~65° con el cubo cerca (75 mm del eje) y ~25° lejos (200 mm).
- La punta tiene que ir a unos **18 mm** sobre la placa (no a 10, el centro del cubo): los dedos miden 24 mm de alto y la columna es más
  ancha que el cubo, así que con la punta más baja el borde del dedo se apoya en la columna y el brazo no llega a su pose.
- Llega de ~70 a ~200 mm del eje a esa altura. Más lejos, el robot tiene que avanzar antes de agarrar.

## Probarlo en Gazebo

```bash
# una vez
python3 ros2_ws/src/caid_gazebo/scripts/gen_practica_brazo.py
cd ros2_ws && colcon build --packages-select caid_description caid_bringup caid_gazebo && source install/setup.bash

# terminal 1: el simulador (sin ventana; con gui:=true se ve)
ros2 launch caid_bringup sim.launch.py world:=$(ros2 pkg prefix caid_gazebo)/share/caid_gazebo/worlds/practica_brazo.world \
    arm:=actuated gui:=false rviz:=false x:=0 y:=0 yaw:=0

# terminal 2 (con el entorno de ROS cargado)
python3 tools/brazo/prueba_agarre_sim.py --uno 180 0 0 --verbose     # un intento, con el detalle de cada etapa
python3 tools/brazo/prueba_agarre_sim.py                              # barrido: 5 distancias x 3 lados x 2 giros del cubo
python3 tools/brazo/prueba_agarre_sim.py --distancias 160 180 --laterales -60 -30 0 30 60 --giros 0 20 45
```

Las posiciones son del **centro del cubo** en `base_link`, respecto del eje del brazo (8,4 mm adelante del centro del chasis). El CSV de cada
corrida queda en `~/caid_datos/brazo/`. Éxito = el cubo queda 12 mm o más sobre su apoyo, sostenido por las garras, 2 s después de levantar.

Cosas que aprendimos armando la prueba:
- Las **ruedas son libres**: si el brazo empuja algo, el robot se corre. La prueba lee la pose real del robot en cada intento y pone el
  cubo respecto de ella; sin eso, un solo choque arruinaba todos los intentos siguientes.
- Entre los eslabones del mismo robot **no hay colisión** (`self_collide` apagado): las garras no chocan entre sí ni con el chasis. Sí chocan
  con todo lo externo (cubo, columna, paredes). El planificador no verifica todavía que el brazo no atraviese el chasis.
- Gazebo no soporta el `mimic` de la garra b: se le manda la orden opuesta a `/sim/arm/claw_b/cmd`.

## Resultados en simulación (01/12/2026)

Cubo sobre su columna de 108,5 mm, robot quieto, punta a 18 mm sobre la placa. Éxito = el cubo sube 12 mm o más sostenido por las garras.

| Distancia al eje | Resultado |
|---|---|
| 120 mm | no agarra (6 de 6): con la pinza a ~52° los dedos chocan y empujan el robot |
| 150 a 200 mm | agarra en 19 de 24; las 5 fallas: 4 con el cubo girado 45° de frente y 1 a 150 mm con el cubo corrido |

Con el cubo a 180 mm de frente y girado 0°, 10°, 20°, 30° y 40°, **agarra siempre**; falla a 45° (le presenta una esquina a la pinza). Corrido
hasta ±40 mm de costado agarra bien (la base gira hasta ±20° para apuntar). Para el 45° exacto el planificador podría probar otro rumbo del robot.

## Comprobado con el robot real (02/12/2026)

Fotos de perfil de tres agarres del robot real (cubo azul, rojo y verde), con los ángulos medidos sobre la imagen (`pose_desde_foto.py`, ~3° de
incertidumbre) y calculada la punta con la cinemática del modelo:

| Cubo | Lectura de la cámara | Hombro | Pinza | Punta (r, z) |
|---|---|---|---|---|
| azul | 0,10 m | 79,8° (su tope es 80°) | 26° | 203 mm, 10 mm |
| rojo | 0,11 → 0,09 m | 60,3° | 35° | 182 mm, 18 mm |
| verde | 0,09 m | 65,8° | 38° | 181 mm, 5 mm |

- **El modelo describe bien el brazo real**: a 203 mm el planificador da una pinza a ~27° y a 182 mm, ~36°; las fotos dieron 26° y 35°.
- El agarre del cubo azul se hizo con el hombro **en su tope**: es el límite del alcance (203 mm a 10 mm de altura), sin margen. Los otros dos tenían 14° a 20° de margen.
- La **lectura de la cámara** (lente → cara del cubo) cambia 0,01 a 0,02 m con el robot quieto, porque el brazo tapa parte del cubo. Sirve como
  referencia, no como medida fina. De las tres fotos: distancia del centro del cubo al eje del brazo ≈ **1000 × D + 92 mm** (±11): `distancia_cubo_al_eje_mm()`.
- Frenar a 0,06-0,07 m de la cámara (como en los frenados autónomos) deja el cubo a ~152-162 mm del eje: dentro de lo que agarra la simulación,
  con la pinza muy inclinada (45° o más). Lo más cómodo es **0,08 a 0,10 m** (172 a 192 mm).
- La torre real es un **cilindro negro de ~30-35 mm** (estimado de las fotos; medir con calibre). La simulación con torre de 35 mm agarra de 150 a
  200 mm (4 de 4); con una de 80 mm (la de los mundos `_simple`), de 170 a 200 mm y falla a 150.

## Lo que sigue

1. **Cámara → posición del cubo.** `caid_vision` ya publica `/vision/cubo/<color>` con el centro en píxeles y el área. Con el ancho real
   del cubo (20 mm) salen el rumbo y la distancia; se convierte a `base_link` con la pose de la cámara.
2. **Enseñarle con la cámara** (sin cinta métrica): con el panel remoto se lleva la pinza al cubo a mano, y se guardan juntos lo que ve la
   cámara y los ángulos del brazo. Con esos pares se ajusta la relación imagen → posición, y absorbe los errores de calibración. El mismo
   procedimiento se puede probar en simulación, donde se conoce la posición verdadera.
3. **Servos nuevos:** medir grados de servo ↔ ángulos de articulación, y los límites reales de cada uno.
4. **Más robustez:** barrido grande con ruido en la posición del cubo, y que el robot corrija avanzando o girando si el cubo queda fuera de alcance.

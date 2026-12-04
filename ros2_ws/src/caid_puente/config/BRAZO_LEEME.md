# Seteos del brazo (copia de referencia)

Los programas leen y guardan estos archivos en `~/caid/config/` de cada PC (fuera del repo).
Acá queda una copia de los del robot, guardados con `brazo_sliders` el 4/12/2026.
Para usarlos en otra PC:

```bash
mkdir -p ~/caid/config
cp ros2_ws/src/caid_puente/config/brazo_*.json ~/caid/config/
```

- `brazo_calibracion.json`: mínimo, máximo y reposo de cada servo (grados nominales:
  500 us = 0, 2500 us = 180). El puente se los pone a la S3 al conectarse.
- `brazo_movimiento.json`: velocidad (grados/s) y modo de cada servo en `brazo_sliders`.
  Hombro `salto +`: en este robot número más grande = brazo arriba, así que **sube de un
  salto** (con fuerza) y baja por la rampa (30 grados/s).

En `brazo_pro` (valores en `caid_puente/brazo_pro.py`):

- Pinza: posiciones fijas 12 (cerrada, sostiene el cubo), 38, 65 y 91 (abierta). `A` cierra y
  `D` abre un paso; al llegar se suelta el servo.
- REPOSO (botón, `R` o `5`): va al reposo y, al llegar, suelta los 4 servos.

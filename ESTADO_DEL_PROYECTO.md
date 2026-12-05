# VELORA — Estado del proyecto

## Puesta en marcha en Windows

El simulador ejecutable vive en `VELORA-rl`. Se reconstruyó con la variante
cinemática del proyecto y lee las dimensiones del `robot.yaml` de esta
carpeta. PyBullet representa el chasis, las ruedas visibles y un volumen de
colisión rectangular que incluye el ancho de las ruedas. El movimiento se
integra a 5.5 Hz y PyBullet comprueba colisiones y simula el LiDAR. El prototipo
actual no modela la tracción, la fricción ni la masa de cada rueda.

Desde esta carpeta, en PowerShell:

```powershell
Set-Location VELORA-rl
$python = ".\.venv\Scripts\python.exe"
& $python -m sim.checks
& $python -m sim.demo_gui --level 1 --debug-rays
& $python -m eval.verify_block_e --run models/windows_curriculum
```

El entorno local `.venv` incluye Python 3.12, PyBullet 3.2.5 de conda-forge,
PyTorch para CPU, Stable-Baselines3, Gymnasium, TensorBoard y ONNX Runtime. En
otra instalación Windows x64, crea un entorno con Python 3.12 y PyBullet
mediante conda-forge e instala en ese mismo entorno las dependencias de
`VELORA-rl/requirements.txt`. En Linux, `requirements.txt` también instala
PyBullet.

```powershell
& $python -m train.train_ppo --level 1 --curriculum --timesteps 300000 --n-envs 4
& $python -m eval.evaluate_baselines --rows 5 --cols 5 --split test --wall-episodes 30 --random-episodes 30 --results logs/windows_check/test_5x5.csv --summary logs/windows_check/test_5x5_summary.csv --trajectory logs/windows_check/test_5x5.png
```

El currículo usa 100 semillas de validación y avanza con al menos 80 % de
éxito. Para evaluar PPO, pasa el par `final_model.zip` y
`final_vecnormalize.pkl` de la misma corrida a
`python -m eval.evaluate_policy`. Para generar `policy.onnx` y `obs_norm.json`,
usa `python -m export.export_onnx` con ese mismo par y `--check`.

Por ejemplo, para una corrida guardada en `models/windows_curriculum`:

```powershell
$run = "models/windows_curriculum"
& $python -m eval.evaluate_policy --level 1 --split test --episodes 30 --model "$run/level1/promoted_model.zip" --vecnormalize "$run/level1/promoted_vecnormalize.pkl" --compare-wall logs/comparacion_nivel1.csv
& $python -m export.export_onnx --model "$run/level1/promoted_model.zip" --vecnorm "$run/level1/promoted_vecnormalize.pkl" --check
```

Un checkpoint `promoted_model.zip` se guarda cuando la política supera el
umbral del nivel correspondiente. Para evaluar ONNX con las mismas semillas,
usa `--onnx` y `--norm-json` en lugar de `--model` y `--vecnormalize`.

### Resultados de referencia con la geometría anterior

| Nivel | PPO | ONNX | Seguidor de pared | Pasos medios PPO / pared |
|---|---:|---:|---:|---:|
| 1 — Pasillo recto | 30/30 | 30/30 | 30/30 | 59.3 / 41.3 |
| 2 — Curva en L | 30/30 | 30/30 | 30/30 | 39.4 / 26.8 |
| 3 — 3×3 fijo | 30/30 | 30/30 | 30/30 | 67.4 / 65.3 |

Se usaron las mismas 30 semillas de test para cada política. En los tres
niveles hubo cero colisiones y PyTorch y ONNX dieron el mismo resultado por
episodio. La mayor diferencia de acción fue `1.79e-7` en pruebas de
1.000 observaciones. Los modelos y estadísticas están en
`VELORA-rl/models/windows_curriculum/level{1,2,3}`. Los CSV y trayectorias
están en `VELORA-rl/logs/windows_check`.
El par `VELORA-rl/models/best_policy.zip` y `VELORA-rl/models/vecnormalize.pkl`
corresponde al 3×3 fijo, el nivel más difícil validado. Su versión ONNX está
en `VELORA-rl/models/windows_curriculum/level3/policy.onnx` y usa el
`obs_norm.json` de la misma carpeta.

En el 5×5 procedural, el checkpoint de 160.000 pasos acumulados obtuvo
23/100 éxitos en validación y 4/30 en test. El seguidor de pared obtuvo
24/30 en las mismas semillas de test del nivel 4. Queda pendiente el umbral
de 80 % de PPO en validación y la validación del 8×8. Los ensayos físicos
y la medición de latencia en Raspberry Pi quedan pendientes.

### Diseño actualizado

El simulador lee en `robot.yaml` un chasis de 140 × 60 mm, ruedas de
26 mm de diámetro, 90 mm entre ejes y 10 mm de despeje al suelo. El LiDAR
está centrado y su plano de escaneo se aproxima a 50 mm sobre el piso.
El ancho de pasillo, las recompensas y los niveles se configuran en
`VELORA-rl/configs/env.yaml`.

Se comprobó un giro completo en el sitio, la detección de paredes y la
llegada a la meta. Los modelos PPO entrenados con la geometría anterior
completaron 30/30 pruebas sin choques en cada uno de los niveles 1, 2 y 3
con el chasis nuevo. Los resultados están en `VELORA-rl/logs/redesign_140x60`.

En las mismas 30 semillas de test del 5×5, el PPO de referencia resolvió
4/30 con ambos chasis. Con el chasis nuevo registró 25 colisiones (12 en
celdas con giro, 9 junto a paredes y 4 en callejones) y un tiempo agotado.
El seguidor de pared resolvió 22/30 con el chasis nuevo y 24/30 con el
anterior, con cero colisiones en ambas pruebas. El CSV de comparación y
las 10 trayectorias de fallo están en `VELORA-rl/logs/redesign_140x60`.

Se realizaron dos continuaciones PPO con el mismo modelo inicial y 20.480
pasos adicionales por corrida. La variante experimental añadió
`--front-clearance-penalty 0.6`, una penalización por avanzar hacia una pared
a menos de 25 cm dentro de un cono frontal de ±20°. Se evaluaron los tres
modelos con las mismas 30 semillas de validación (10020–10049), distintas
de las usadas para seleccionar los checkpoints de estas dos corridas.

| Modelo | Llegadas | Colisiones | Colisiones en celdas con giro |
|---|---:|---:|---:|
| Punto de partida | 8/30 | 20 | 8 |
| Continuación con recompensa habitual | 10/30 | 17 | 8 |
| Continuación con penalización frontal | 7/30 | 22 | 10 |

La continuación con recompensa habitual quedó como candidata para la
siguiente ronda en `models/redesign_5x5_continuation`. El 80 % de éxito
en validación sigue pendiente. Los datos de esta comparación están en
`VELORA-rl/logs/redesign_140x60/level4_validation_*.csv`.

### Entrenamiento por tamaños intermedios

La nueva ronda partió de `models/redesign_5x5_continuation` y encadenó
laberintos procedurales de 3×3, 4×4 y 5×5. Cada etapa usó cuatro entornos
y un presupuesto de 40.960 pasos. El parámetro `--maze-size` cambia el
tamaño dentro del nivel procedural. Los controles de cada etapa seleccionan
el checkpoint por llegadas y, en caso de empate, por menos colisiones.

Los cuatro modelos se compararon en los mismos 100 episodios de 5×5, con
semillas de validación 10000–10099 y las perturbaciones del entorno activas.

| Checkpoint | Llegadas | Colisiones | Colisiones en celdas con giro |
|---|---:|---:|---:|
| Modelo de partida | 32/100 | 59 | 25 |
| Después de 3×3 | 38/100 | 51 | 8 |
| Después de 4×4 | 40/100 | 52 | 10 |
| Después de 5×5 | 35/100 | 55 | 12 |

El checkpoint después de 4×4 obtuvo más llegadas. Su modelo y la
normalización correspondiente están en `models/redesign_staged_4x4` dentro
de `VELORA-rl`. De sus 52 colisiones, 27 ocurrieron en celdas de callejón,
15 junto a paredes y 10 en celdas con giro. El 8×8 queda pendiente del
umbral de 80 llegadas de 100 en 5×5. La comparación por modelo y los CSV
por episodio están en `VELORA-rl/logs/redesign_staged_validation`.

### Cómo empezar la práctica de escape en 5×5

Desde la carpeta `VELORA` en PowerShell:

```powershell
Set-Location VELORA-rl
$python = ".\.venv\Scripts\python.exe"
$base = "models/redesign_staged_4x4"
& $python -m train.train_ppo --level 4 --dead-end-start-prob 0.3 --timesteps 40960 --n-envs 4 --run-name escape_5x5 --resume-model "$base/best_model.zip" --resume-vecnorm "$base/best_vecnormalize.pkl"
```

En aproximadamente tres de cada diez episodios de entrenamiento, el
simulador intenta empezar dentro de un callejón con el robot orientado hacia
el fondo. La meta sigue estando en el laberinto 5×5. La validación y el test
usan la salida habitual. Esta opción se comprobó con un entrenamiento
corto para verificar la reanudación y el guardado de archivos.

Después de la corrida, evalúa el checkpoint en las mismas 100 semillas de
validación:

```powershell
$run = "models/escape_5x5"
$out = "logs/escape_5x5/validation"
& $python -m eval.evaluate_policy --level 4 --split val --episodes 100 --model "$run/best_model.zip" --vecnormalize "$run/best_vecnormalize.pkl" --results "${out}.csv" --summary "${out}_summary.csv" --trajectory-prefix "$out" --worst-trajectories
```

La primera corrida de escape, con 40.960 pasos adicionales y una probabilidad
de inicio en callejón de 0,3, se evaluó en las mismas semillas 10000–10099.

| Modelo | Llegadas | Colisiones totales | Colisiones en callejones | Tiempo agotado |
|---|---:|---:|---:|---:|
| Checkpoint después de 4×4 | 40/100 | 52 | 27 | 8 |
| Primera práctica de escape | 42/100 | 49 | 32 | 9 |

El checkpoint de escape obtuvo dos llegadas más y cinco colisiones más en
celdas de callejón. El CSV por episodio y las diez trayectorias están en
`VELORA-rl/logs/escape_5x5`. El objetivo de 80 llegadas sigue pendiente.

### Navegación con memoria de los pasillos

El navegador de `eval/grid_navigation.py` construye durante el recorrido
un registro de los pasos abiertos a partir del LiDAR y la odometría. En
cada cruce puede elegir otro pasillo o retroceder por una ruta recorrida.
Usa el tamaño de celda, el grosor de pared y el tamaño total de la
cuadrícula como parámetros. La posición de la meta se obtiene del vector
inicial disponible para el robot. El planificador opera con los datos
medidos y los pasos que ha descubierto. El último checkpoint PPO obtuvo
42/100 llegadas en la validación del 5×5.

| Laberinto | Validación | Test | Colisiones en los 200 episodios |
|---|---:|---:|---:|
| 5×5 | 100/100 | 100/100 | 0 |
| 8×8 | 89/100 | 92/100 | 0 |

La validación usó las semillas 10000–10099 y el test 20030–20129.
Las pruebas usaron las perturbaciones del entorno y un límite de
1.000 pasos por episodio. Los 19 fallos del 8×8 fueron por tiempo
agotado. El CSV consolidado, los resultados por episodio y las
trayectorias están en `VELORA-rl/logs/grid_nav`.

Se puede abrir en PyBullet desde `VELORA-rl` con:

```powershell
& .\.venv\Scripts\python.exe -m sim.demo_gui --navigator --level 5 --episodes 1 --speed 2
```

### PyBullet con ROS 2 Jazzy

El puente `ros_velora.bridge` publica `/scan` (`LaserScan`), `/odom`
(`Odometry`) y `/goal_pose` (`PoseStamped`) con la misma marca de tiempo.
El nodo `ros_velora.controller` recoge esas tres lecturas y publica
`/cmd_vel` (`Twist`), con velocidad lineal en m/s y angular en rad/s.
El puente avanza PyBullet al recibir el comando. `/velora/status` publica
el resultado del episodio.

Desde la carpeta `VELORA` en PowerShell, este comando arranca los dos
procesos en Ubuntu de WSL:

```powershell
wsl -d Ubuntu -- bash -lc 'cd VELORA-rl && source /opt/ros/jazzy/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && ~/.local/share/velora/ros-jazzy/bin/python -m ros_velora.launch --level 5 --seed 10000 --speed 10'
```

El lanzamiento usa el navegador con memoria por defecto. Para usar el PPO
entrenado, selecciona el nivel y pasa el checkpoint y su normalización:

```powershell
wsl -d Ubuntu -- bash -lc 'cd VELORA-rl && source /opt/ros/jazzy/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && ~/.local/share/velora/ros-jazzy/bin/python -m ros_velora.launch --level 3 --seed 10000 --speed 10 --model models/windows_curriculum/level3/promoted_model.zip --vecnormalize models/windows_curriculum/level3/promoted_vecnormalize.pkl'
```

`--gui` abre PyBullet si WSLg está disponible. `--speed` solo cambia el
ritmo de reproducción. Los módulos `ros_velora.bridge` y
`ros_velora.controller` también se pueden iniciar en terminales distintas.
El entorno Python está en el disco de WSL para evitar la sobrecarga de
OneDrive. Para reconstruirlo en Ubuntu 24.04 con ROS 2 Jazzy:

```bash
python3 -m venv ~/.local/share/velora/ros-jazzy
~/.local/share/velora/ros-jazzy/bin/python -m pip install -r ros_velora/requirements.txt
```

Si pip descarga el código fuente de PyBullet, la compilación requiere un
compilador C++ y las cabeceras de Python. Esta instalación reutilizó el
binario Linux de PyBullet 3.2.7 que ya venía en la carpeta del proyecto.

En la prueba integrada con ROS 2, el navegador resolvió el 8×8 en
356 pasos y el checkpoint PPO resolvió el 3×3 fijo en 64 pasos, ambos
con la semilla 10000 y sin colisiones. La prueba con el puente solo
terminó con cero pasos por falta de comandos. Los registros y los tipos
de tópico comprobados están en `VELORA-rl/logs/ros_velora`. El 8×8
también se probó con la ventana de PyBullet en WSLg.

### Demostración de VELORA

Desde PowerShell en la carpeta `VELORA`, el siguiente comando abre
los dos retos con el navegador con memoria:

```powershell
wsl -d Ubuntu -- bash -lc 'cd VELORA-rl && source /opt/ros/jazzy/setup.bash && ~/.local/share/velora/ros-jazzy/bin/python -m ros_velora.showcase --speed 5'
```

- **8×8, semilla 10073.** La ruta mínima cruza 52 pasos entre celdas y
  tiene 23 giros. El 8×8 de la demo original tenía 19 pasos entre celdas
  y 5 giros.
- **10×10, semilla 10058.** La ruta mínima cruza 42 pasos entre celdas
  y tiene 25 giros. La cuadrícula contiene 100 celdas.

La demo gráfica con ROS 2 llegó a ambas metas sin colisiones. El 8×8
tomó 681 pasos y el 10×10 tomó 741.

En una tanda de test del 10×10 con las semillas 20030–20049, el
navegador llegó a la meta en 17 de 20 mapas. Registró cero colisiones
y tres episodios por tiempo agotado. Los CSV y las trayectorias están
en `VELORA-rl/logs/showcase_challenge`.

La secuencia completa (`--scenario all`) permite contar la historia
desde el pasillo hasta los retos:

- **Pasillo recto, curva en L y 3×3 fijo.** Muestra lo que hacen los
  modelos PPO entrenados.
- **5×5 y 8×8 procedurales.** Muestra al navegador con memoria explorando
  los pasillos y volviendo a cruces.
- **Cierre.** Expón el resultado de las pruebas completas. El navegador
  completó 100/100 en el test del 5×5 y 92/100 en el del 8×8, con cero
  colisiones. Las corridas en vivo son muestras de esos escenarios.

Añade `--scenario ppo` para mostrar solo los modelos entrenados,
`--scenario 10x10` para abrir solo la cuadrícula grande u
`--scenario 8x8 --seed 10002` para mostrar otra geometría. Todos los
episodios tienen un límite de 1.000 pasos. El terminal identifica el
controlador y muestra el resultado y los pasos de cada recorrido.
`--headless` permite repasar la secuencia por consola.

Gazebo con TurtleBot3 puede servir para demostrar la portabilidad a otro
simulador y otro robot. VELORA recibe también `/goal_pose` y sincroniza
los mensajes del puente PyBullet por marca de tiempo. Un montaje con
Gazebo tendría que suministrar la meta, sincronizar sus lecturas y
volver a medir los resultados con el nuevo robot.
 [Integración de Gazebo con ROS 2](https://gazebosim.org/docs/harmonic/ros2_integration/)

## Registro histórico de la implementación anterior

Las secciones siguientes describen una versión previa. Los CSV y gráficos
históricos se conservaron. Los modelos originales de niveles 1 a 3 y el
simulador con URDF que se mencionan en esas secciones no estaban en la carpeta
recibida.

> Documento de referencia de la versión anterior del proyecto.
> Cubre el robot físico (documentos 02 y 04) y, sobre todo, la parte de
> simulación y aprendizaje por refuerzo ya implementada (Bloques A–E).
>
> Último commit: `df6eaba` — *Bloques A-E: simulador, entorno Gymnasium,
> lineas base y primer PPO*.

---

## 1. Resumen en una frase

Tenemos un **robot diferencial VELORA modelado en PyBullet** a partir de un
único `robot.yaml`, un **entorno Gymnasium** con LiDAR RPLIDAR A1M8 realista,
dos **políticas de referencia** (aleatoria y seguidor de pared) y **tres
políticas PPO entrenadas** que resuelven pasillo recto, curva en L y un 3×3
fácil con **100 % de éxito y 0 % de colisiones** en validación.

---

## 2. Objetivo del proyecto

Construir un robot autónomo capaz de **resolver un laberinto físico** usando:

- un **LiDAR RPLIDAR A1M8** como único sensor de percepción;
- **odometría** para conocer el vector relativo a la meta (variante A);
- una **política neuronal entrenada en simulación** (PPO) que se exportará y
  ejecutará en una Raspberry Pi 4 a bordo.

El entrenamiento **no usa el mapa**: la política solo ve el LiDAR de 72
sectores y el vector a la meta. El mapa se usa únicamente para generar el
entorno y calcular recompensas.

Meta del proyecto: **≥ 60 % de éxito en el laberinto real** (Bloque I).

---

## 3. Decisiones de diseño cerradas (A4, A5, A6)

| Parámetro | Valor | Motivo |
|---|---:|---|
| Diámetro del robot | **0.20 m** | Diagonal de la huella 150 × 130 mm |
| Ancho de pasillo | **0.60 m** | 3.0 × el diámetro (mínimo 2.5 ×) |
| Velocidad lineal máx. | **0.35 m/s** | Dentro del objetivo 0.2–0.4 m/s |
| Velocidad angular máx. | **1.5 rad/s** | Límite de software conservador (~86 °/s) |
| Frecuencia de control | **5.5 Hz** | Sincronizada con el barrido del A1M8 |
| Física de PyBullet | **240 Hz** | Se reparte con un acumulador por paso de control |
| Masa total | **0.80 kg** | LiDAR 0.17 kg + ruedas + chasis + electrónica |

**Variante de meta A:** el robot conoce distancia y ángulo a la meta por
odometría, pero **no conoce el mapa**. La variante B (explorar hasta detectar
la salida) queda como extensión.

**Acción continua:** `a = [v, ω]` en `[-1, 1]`, escalada a los límites reales
y suavizada para limitar la aceleración.

### Robot y LiDAR

- Chasis 150 × 120 × 50 mm, despeje 9 mm, dos plataformas (PETG).
- 4 ruedas Ø35 × 10 mm, 2 motores, tracción diferencial **skid-steering**,
  sin rueda loca.
- RPLIDAR A1M8 real: 96.8 × 70.3 × 55 mm, 170 g, sobre soporte de 15 mm.
  Plano de escaneo a **0.102 m** del suelo.
- Rango 0.15–12 m (recorte de simulación/política: **3.0 m**).
- 72 sectores de 5°; en simulación se lanzan **720 rayos** (0.5°) y se agrupan.
- Ruido calibrado: `σ(d) = 5 mm + 1 % de d`, cuantizado a 0.5 mm, con 2 % de
  lecturas inválidas.

> El **URDF se genera desde `robot.yaml`** en cada arranque. Si cambia una
> medida, el simulador y el firmware deben leer el mismo archivo.

---

## 4. Arquitectura del repositorio

```
VELORA/
├── 01_modelo_rl_pybullet.md      # plan técnico del modelo RL
├── 02_robot_arquitectura_armado.md
├── 03_pasos_modelo_rl.md         # checklist A–J de la parte RL
├── 04_pasos_robot.md             # checklist A–I del robot físico
├── informe_robot_laberinto.md
├── robot.yaml                    # especificación de diseño del robot
└── VELORA-rl/
    ├── configs/
    │   ├── robot.yaml            # fuente única de verdad (simulación)
    │   └── env.yaml              # LiDAR, episodio, recompensa y semillas
    ├── sim/
    │   ├── robot.py              # URDF + cinemática diferencial
    │   ├── robot_urdf/velora_robot.urdf
    │   ├── lidar.py              # rayTestBatch + ruido del A1M8
    │   ├── preprocess.py         # 72 sectores (compartido con el robot real)
    │   ├── maze_generator.py     # DFS, laberintos fijos y niveles
    │   ├── maze_env.py           # entorno Gymnasium
    │   ├── demo_gui.py           # visor del abanico LiDAR
    │   ├── load_config.py
    │   ├── verify_block_b.py
    │   └── verify_block_c.py
    ├── train/
    │   └── train_ppo.py          # PPO + VecNormalize + TensorBoard
    ├── eval/
    │   ├── policies.py           # aleatoria y seguidor de pared
    │   ├── evaluate_baselines.py
    │   ├── evaluate_policy.py    # evalúa un modelo PPO
    │   ├── verify_block_d.py
    │   └── verify_block_e.py
    ├── demos/                    # simulacion visual con los modelos
    │   ├── demo_policy.py
    │   ├── run_demo.sh
    │   └── previews/             # GIF de los niveles 1, 2 y 3
    ├── export/                   # reservado para ONNX (Bloque H)
    ├── models/                   # checkpoints y modelos finales
    ├── logs/                     # TensorBoard, CSV, logs y PNG
    ├── requirements.txt
    └── venv/
```

---

## 5. Qué está implementado

### 5.1 Simulador (Bloque B)

`sim/robot.py` genera el URDF y controla el robot con cinemática diferencial:

- `DifferentialRobot.set_velocity(v, ω)` con límites y aceleración suavizada.
- 4 ruedas con fricción y batalla; el robot **no atraviesa paredes**.
- LiDAR anclado al link `lidar_link`: los rayos acompañan la pose real.
- Convención ROS (0° al frente, sentido antihorario); el driver real debe
  publicar el A1M8 con la misma convención.

`sim/lidar.py` implementa `rayTestBatch` con 720 rayos, ruido dependiente del
rango y dropouts. `sim/preprocess.py` convierte cualquier vuelta en **72
sectores normalizados** y es el mismo código que usará el robot real.

`sim/maze_generator.py`:

- Generación **DFS determinista** por semilla, con bucles y ruido de grosor y
  ángulo de pared.
- Semillas separadas y validadas por split:
  `train 0–9999`, `val 10000–10099`, `test 20000–20199`.
- `Maze.get_goal_vector()`, centros de celda y heading inicial.
- Laberintos fijos para el currículo:
  - `straight_corridor`: 1 × 4, meta al este.
  - `l_corridor`: 2 × 2 con un giro.
  - `easy_maze`: 3 × 3 con dos giros y avance monótono a la meta.
  - `fixed_maze`: 3 × 3 serpentino, conservado para pruebas y para el Bloque F.

### 5.2 Entorno Gymnasium (Bloque C)

`sim/maze_env.py` define `MazeEnv(gym.Env)` con **cliente PyBullet propio**
(`p.DIRECT`), de modo que varios entornos corren en procesos separados sin
compartir estado.

| Elemento | Detalle |
|---|---|
| Observación | **293 valores** |
| Acción | **2 valores** `[v, ω]` en `[-1, 1]` |
| Episodio | `max_steps=1000` (182 s a 5.5 Hz) |
| Meta | centro del robot a ≤ **0.15 m** del centro de meta |
| Asentamiento | 0.25 s antes de la primera lectura |
| Frame stacking | 4 fotogramas LiDAR |

Composición de la observación:

| Índices | Contenido |
|---|---|
| `0:288` | LiDAR 72 sectores × 4 fotogramas |
| `288` | distancia normalizada a la meta |
| `289:291` | `sin(ángulo)`, `cos(ángulo)` |
| `291:293` | acción anterior `(v, ω)` normalizada |

`info` incluye éxito, colisión, distancia, ángulo, LiDAR mínimo, semilla,
nivel, split, pasos, acción aplicada y pose.

**Recompensa actual (v2):**

```yaml
goal: 100.0
collision: -50.0
step: -0.05
progress_scale: 10.0   # +10 por metro acercado
timeout: -20.0
```

La v1 del Bloque C usaba `step=-0.01` y `timeout=0`. En E6 se cambió a v2
porque en laberintos con varios giros la política aprendía a **quedarse
quieta** para no chocar.

### 5.3 Líneas base (Bloque D)

`eval/policies.py`:

- `RandomPolicy`: acciones uniformes en `[-1, 1]`.
- `WallFollower`: sigue la pared derecha con los 72 sectores, frena ante
  esquinas, gira en el sitio y hace una maniobra de escape si lleva muchos
  pasos sin acercarse a la meta. **No usa el mapa.**

Resultados (100 episodios val del seguidor, 50 aleatorios):

| Laberinto | Aleatoria | Seguidor de pared |
|---|---:|---:|
| 3×3 | 0 % | **99 %** |
| 4×4 | 0 % | **90 %** |
| 5×5 | 0 % | **80 %** |

En 5×5 el seguidor no choca (0 %), pero el 20 % restante son **timeouts**:
bucles abiertos que atrapan una regla de pared pura.

### 5.4 Entrenamiento PPO (Bloque E)

`train/train_ppo.py`:

- `MlpPolicy` con red `[128, 128]`.
- `SubprocVecEnv` con **4 entornos** (nivel 3 usó 8 para acelerar).
- `VecNormalize` sobre observación y recompensa, guardado junto al modelo.
- TensorBoard, checkpoints cada 100 000 pasos y reanudación.
- Hiperparámetros del documento 01:

| Hiperparámetro | Valor |
|---|---|
| `n_steps` | 1024 |
| `batch_size` | 256 |
| `n_epochs` | 10 |
| `gamma` | 0.99 |
| `gae_lambda` | 0.95 |
| `clip_range` | 0.2 |
| `ent_coef` | 0.005 |
| `learning_rate` | 3e-4 → 3e-5 lineal |

**Niveles del currículo** (`MazeEnv(level=1|2|3)`):

| Nivel | Mapa | Dificultad |
|---|---|---|
| 1 | pasillo recto 1×4 | avanzar recto |
| 2 | curva en L 2×2 | un giro de 90° |
| 3 | 3×3 fácil con dos giros | dos giros, avance monótono |

`eval/evaluate_policy.py` evalúa 100 episodios de validación y genera CSV por
episodio, resumen y cinco trayectorias PNG.

---

## 6. Resultados medidos

### Entrenamiento

| Nivel | Entornos | Pasos | Tiempo | Velocidad |
|---|---:|---:|---:|---:|
| 1 | 4 | 200 704 | 686 s | ~292 pasos/s |
| 2 | 4 | 303 104 | 1129 s | ~269 pasos/s |
| 3 | 8 | 303 104 | 775 s | ~391 pasos/s |

### Evaluación (100 episodios de validación)

| Nivel | Éxito | Colisiones | Timeouts | Pasos medios | Giro total medio |
|---|---:|---:|---:|---:|---:|
| 1 — pasillo | **100 %** | 0 % | 0 % | 26.0 | 4.7 rad |
| 2 — curva en L | **100 %** | 0 % | 0 % | 12.0 | 5.8 rad |
| 3 — 3×3 fácil | **100 %** | 0 % | 0 % | 25.9 | 7.6 rad |

Artefactos en `logs/`:

- `ppo_level{1,2,3}_results.csv` y `ppo_level{1,2,3}_summary.csv`.
- `block_e_trajectory_{1..5}.png`, `block_e_level2_trajectory_{1..5}.png`,
  `block_e_level3_trajectory_{1..5}.png`.

---

## 7. Verificaciones automáticas

Cada bloque tiene su propio verificador. **Todas pasan** en el estado actual.

```bash
cd VELORA-rl
source venv/bin/activate

python sim/verify_block_b.py          # B1–B12: robot, LiDAR, laberintos
python sim/verify_block_c.py          # C1–C8: entorno Gymnasium
python -m eval.verify_block_d --workers 4   # D1–D4: líneas base
python -m eval.verify_block_e         # E1–E7: PPO y resultados
```

| Bloque | Qué comprueba |
|---|---|
| B | URDF, cinemática, límites, LiDAR, ruido, 72 sectores, colisiones, DFS y semillas |
| C | espacios, `reset/step`, recompensa, colisión/meta, `check_env`, velocidad |
| D | aleatoria ≤ 5 %, pared ≥ 90 % en 3×3, tablas y trayectoria |
| E | nivel 1/2/3, modelos, `VecNormalize`, checkpoints, TensorBoard y éxito ≥ 50 % |

Rendimiento medido en `DIRECT`: **~80–170 pasos/s por entorno** (720 rayos a
240 Hz), según la carga de CPU. El objetivo de 500 pasos/s no se alcanza; se
compensa con varios entornos en paralelo.

---

## 8. Cómo usar el proyecto

### Instalación

```bash
cd VELORA-rl
python -m venv venv
source venv/bin/activate
pip install -r requirements.txt
python -c "import pybullet, gymnasium, stable_baselines3"
```

Versiones verificadas: Python del `venv`, **SB3 2.9.2**, **Gymnasium 1.4.0**,
**PyBullet 3.2.7**, **PyTorch 2.15.0+cu132**, **NumPy 2.5.4**.

### Entrenar

```bash
# Nivel 1 (desde cero)
python -m train.train_ppo --level 1 --timesteps 200000

# Niveles 2 y 3 (desde cero; ver nota de VecNormalize)
python -m train.train_ppo --level 2 --timesteps 300000
python -m train.train_ppo --level 3 --timesteps 300000 --n-envs 8
```

Salidas: `models/levelN/ppo_levelN_final.zip`,
`models/levelN/ppo_levelN_vecnormalize.pkl`, checkpoints, Monitor CSV y
eventos de TensorBoard.

### Evaluar

```bash
python -m eval.evaluate_policy --level 1 --episodes 100 \
  --model models/level1/ppo_level1_final.zip \
  --vecnormalize models/level1/ppo_level1_vecnormalize.pkl \
  --results logs/ppo_level1_results.csv \
  --summary logs/ppo_level1_summary.csv \
  --trajectory-prefix logs/block_e_trajectory
```

### Ver la simulación con los modelos entrenados

```bash
./demos/run_demo.sh                          # nivel 1, 3 episodios
./demos/run_demo.sh --level all --episodes 2 # los tres niveles
./demos/run_demo.sh --level 3 --speed 1.5    # más rápido
```

Genera además GIF por nivel (no necesita ventana):

```bash
./demos/run_demo.sh --headless --level all --episodes 1 --speed 0 \
  --pause 0 --record-dir demos/previews
```

Los GIF de referencia están en `VELORA-rl/demos/previews/`.

### TensorBoard

```bash
tensorboard --logdir logs/tensorboard
```

### Ver el LiDAR en ventana

```bash
python sim/demo_gui.py
```

---

## 9. Decisiones y lecciones aprendidas

1. **`robot.yaml` es la única fuente de verdad.** El URDF se regenera y el
   robot real leerá el mismo archivo. Evita que simulación y hardware se
   desincronicen.

2. **`VecNormalize.load` debe envolver un `VecEnv` plano.** Si se le pasa otro
   `VecNormalize`, la observación se normaliza dos veces: el entrenamiento
   parece correcto pero la política falla al evaluar. Este bug se detectó y
   corrigió en el Bloque E.

3. **Los niveles 2 y 3 se entrenan desde cero.** Al reanudar desde otro nivel,
   las estadísticas de normalización cambian con el mapa y el valor de la red
   queda descalibrado; la política puede colapsar. Entrenar desde cero con la
   normalización propia del nivel es más estable.

4. **La recompensa se ajusta mirando trayectorias, no solo la curva.** La v1
   bastó para el pasillo, pero en el 3×3 la política se quedaba quieta. Subir
   el coste del paso a `-0.05` y añadir `-20` por timeout (v2) resolvió el
   mínimo local.

5. **El 3×3 serpentino es demasiado duro para la v2.** Obliga a alejarse de la
   meta y crea un mínimo local del progreso. Se sustituyó por un **3×3 fácil
   con dos giros y avance monótono**; el serpentino se reserva para el
   Bloque F con bono de exploración.

6. **El seguidor de pared es una línea base fuerte en 3×3 (99 %).** Sirve para
   saber cuándo la política PPO realmente aporta valor.

---

## 10. Estado frente al plan

| Bloque | Semana | Estado |
|---|---|---|
| A — Definiciones y configuración | 1 | ✅ completado |
| B — Simulador base | 1–2 | ✅ completado y verificado |
| C — Entorno Gymnasium | 2 | ✅ completado y verificado |
| D — Líneas base | 2 | ✅ completado y verificado |
| E — Primer entrenamiento PPO | 3 | ✅ completado y verificado |
| F — Currículum y robustez | 4 | ⬜ siguiente |
| G — Evaluación y comparación | 5 | ⬜ pendiente |
| H — Exportación ONNX | 5–6 | ⬜ pendiente |
| I — Sim-to-real | 6–7 | ⬜ pendiente |
| J — Cierre e informe | 8 | ⬜ pendiente |

Hito de la Semana 3 (**≥ 50 % en 3×3 fácil**): **cumplido con 100 %**.

---

## 11. Qué viene ahora (Bloque F)

El siguiente bloque es **currículum y robustez**:

1. **`curriculum.py`**: subir de nivel automáticamente al superar 80 % de éxito
   en los últimos 100 episodios (recto → 1 curva → 3×3 → 5×5 → 8×8 con bucles).
2. **Bono de exploración**: +0.05 por visitar una celda nueva (cuadrícula
   interna del episodio). Es lo que permitirá atacar el serpentino y laberintos
   con callejones.
3. **Penalizaciones restantes**: cercanía a pared, giro excesivo y timeout.
4. **Randomización**: ruido LiDAR y dropouts por episodio; fricción, masa,
   factor de velocidad de ruedas (±10 %), error de odometría y posición del
   LiDAR (±1 cm).
5. **Retardo de actuación**: aplicar la acción 1–2 pasos tarde, al azar.
6. **Entrenamiento largo** hasta **≥ 80 % en laberintos medianos de validación**
   (hito de la Semana 4).

Después: evaluación en test (G), exportación ONNX y paridad (H), sim-to-real
con el robot físico (I) y cierre (J).

---

## 12. Mapa rápido de archivos clave

| Archivo | Para qué sirve |
|---|---|
| `VELORA-rl/configs/robot.yaml` | Medidas, velocidades, LiDAR y control |
| `VELORA-rl/configs/env.yaml` | LiDAR simulado, episodio, recompensa y semillas |
| `VELORA-rl/sim/robot.py` | URDF y movimiento diferencial |
| `VELORA-rl/sim/lidar.py` | Rayos, ruido y dropouts |
| `VELORA-rl/sim/preprocess.py` | 72 sectores compartidos sim/real |
| `VELORA-rl/sim/maze_generator.py` | Laberintos y niveles 1–3 |
| `VELORA-rl/sim/maze_env.py` | Entorno Gymnasium |
| `VELORA-rl/train/train_ppo.py` | Entrenamiento PPO |
| `VELORA-rl/eval/evaluate_policy.py` | Evaluación de la política |
| `VELORA-rl/eval/policies.py` | Líneas base |
| `VELORA-rl/demos/demo_policy.py` | Simulación visual en PyBullet |
| `VELORA-rl/demos/previews/` | GIF de los niveles 1, 2 y 3 |
| `VELORA-rl/models/level{1,2,3}/` | Modelos y `VecNormalize` |
| `VELORA-rl/logs/` | Resultados, TensorBoard y trayectorias |
| `VELORA-rl/README.md` | Guía técnica detallada por bloque |

---

*Documento generado a partir del estado real del repositorio y de las
verificaciones ejecutadas. Si cambia un parámetro en `robot.yaml` o
`env.yaml`, conviene actualizar las tablas de este documento y volver a pasar
los cuatro verificadores.*

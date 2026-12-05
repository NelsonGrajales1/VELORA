# Pasos detallados — Modelo RL en PyBullet

> Convierte `01_modelo_rl_pybullet.md` en pasos pequeños. Cada paso tiene: **qué hacer**, **por qué** y **Listo cuando…** (criterio para marcarlo).
> Regla de oro: no pases al siguiente paso hasta cumplir el "Listo cuando". Marca con `[x]` a medida que avances.

---

## BLOQUE A — Preparación (Semana 1)

- [ ] **A1. Crear el repositorio `maze-rl`**
  Crea la carpeta y la estructura base (`configs/`, `sim/`, `train/`, `eval/`, `export/`, `models/`, `logs/`) e inicia Git.
  *Por qué:* orden desde el día uno; permite volver atrás si algo se rompe.
  **Listo cuando:** el repo tiene el primer commit con las carpetas vacías y un README.

- [ ] **A2. Crear entorno virtual e instalar dependencias**
  `python -m venv venv`, activar, y `pip install pybullet gymnasium stable-baselines3[extra] onnx onnxruntime numpy matplotlib tensorboard`. Guarda `requirements.txt`.
  **Listo cuando:** `python -c "import pybullet, gymnasium, stable_baselines3"` no da errores.

- [ ] **A3. Probar que PyBullet funciona**
  Escribe un script que abra `p.connect(p.GUI)`, cargue el plano y un cubo, y avance 500 pasos.
  **Listo cuando:** ves la ventana con el cubo cayendo y se cierra sin errores.

- [x] **A4. Definir las especificaciones físicas (con el documento del robot)**
  Decide: diámetro del robot, ancho de pasillo (≥ 2.5× el diámetro), velocidad lineal máxima, velocidad angular máxima, frecuencia de control (5–10 Hz; elegido 5.5 Hz para el A1M8).
  **Listo cuando:** tienes los 5 números anotados.

- [x] **A5. Crear `configs/robot.yaml`**
  Escribe los valores del paso A4 más radio de rueda, separación entre ruedas, rango mínimo/máximo del LiDAR, número de sectores (72) y altura del LiDAR.
  *Por qué:* es la única fuente de verdad que también usará el robot real.
  **Listo cuando:** el archivo existe y un script de Python lo lee e imprime sin error.

- [x] **A6. Decidir la variante de meta y el tipo de acción**
  Por defecto: variante A (se conoce el vector relativo a la meta) y acciones continuas (v, ω). Anótalo en el README.
  **Listo cuando:** la decisión está escrita en el README.

---

## BLOQUE B — Simulador base (Semanas 1–2)

- [x] **B1. Crear un robot diferencial simple**
  Crea el robot (4 ruedas, 2 por lado, o un URDF equivalente) usando las medidas de `robot.yaml`.
  **Listo cuando:** el robot aparece en la simulación con el tamaño correcto.

- [x] **B2. Hacer que el robot se mueva**
  Implementa una función `set_velocity(v, w)` que convierta (v, ω) en velocidades de rueda izquierda/derecha y las aplique.
  *Fórmulas:* `v_der = v + w·L/2`, `v_izq = v − w·L/2` (L = separación entre ruedas).
  **Listo cuando:** `v=0.2, w=0` avanza recto y `v=0, w=1` gira en su sitio.

- [x] **B3. Limitar velocidades y aceleración**
  Añade límites máximos y suavizado de aceleración tomados de `robot.yaml`.
  **Listo cuando:** pedirle una velocidad enorme no la supera y los cambios bruscos se suavizan.

- [x] **B4. Implementar un LiDAR básico con `rayTestBatch`**
  Lanza 720 rayos (0.5° cada uno) desde la pose del link `lidar_link` hasta el rango máximo y obtén las distancias.
  **Listo cuando:** frente a una pared, los rayos que la golpean devuelven la distancia correcta.

- [x] **B5. Dibujar los rayos para verificar**
  Usa `p.addUserDebugLine` para visualizar los rayos en la GUI (solo para depurar).
  **Listo cuando:** ves el abanico de rayos y coincide con las paredes.

- [x] **B6. Añadir ruido y fallos al LiDAR**
  Suma ruido gaussiano dependiente del rango (`5 mm + 1%` de la distancia, como el A1M8) y convierte un pequeño porcentaje de lecturas en "inválidas" (como hace el sensor real).
  **Listo cuando:** dos lecturas seguidas desde la misma posición son ligeramente distintas y algunas salen inválidas.

- [x] **B7. Agrupar el LiDAR en 72 sectores**
  Escribe `preprocess.py`: para cada sector de 5° toma el **mínimo**, recorta al rango máximo (p. ej. 3 m) y normaliza a [0,1]. Trata las lecturas inválidas como "rango máximo".
  *Importante:* este archivo se copiará tal cual al robot real.
  **Listo cuando:** devuelve siempre un vector de 72 valores entre 0 y 1.

- [x] **B8. Crear un laberinto fijo de prueba**
  Con cajas (`createMultiBody`), construye un laberinto pequeño a mano.
  **Listo cuando:** el robot colisiona con las paredes y no las atraviesa.

- [x] **B9. Escribir el generador de laberintos**
  Implementa el algoritmo DFS (*recursive backtracker*) sobre una cuadrícula. Convierte celdas y paredes en cajas con el ancho de pasillo de `robot.yaml`.
  **Listo cuando:** `generate_maze(seed)` produce siempre el mismo laberinto con la misma semilla y laberintos distintos con semillas distintas.

- [x] **B10. Añadir bucles (loops) y ruido**
  Abre algunas paredes al azar para que haya más de un camino, y varía ligeramente el grosor/ángulo de las paredes.
  **Listo cuando:** los laberintos ya no tienen un único camino y se ven "menos perfectos".

- [x] **B11. Separar semillas de train / val / test**
  Define rangos fijos (por ejemplo train 0–9999, val 10000–10099, test 20000–20199).
  **Listo cuando:** está documentado y el código nunca mezcla los rangos.

- [x] **B12. Definir inicio y meta**
  El inicio es una celda y la meta es la celda más lejana (o una esquina). Calcula la distancia y el ángulo a la meta desde la pose del robot.
  **Listo cuando:** `get_goal_vector()` devuelve distancia y ángulo correctos en una prueba manual.

---

## BLOQUE C — Entorno Gymnasium (Semana 2)

- [x] **C1. Crear la clase `MazeEnv(gym.Env)`**
  Define `observation_space` (Box) y `action_space` (Box de 2 valores entre −1 y 1).
  **Listo cuando:** la clase se importa sin errores.
  **Hecho:** `sim/maze_env.py`; observación `Box(293,)` en `[-1, 1]` y acción `Box(2,)` normalizada.

- [x] **C2. Implementar `reset()`**
  Genera el laberinto, coloca el robot en el inicio, devuelve la primera observación.
  **Listo cuando:** `env.reset()` devuelve una observación con la forma correcta.
  **Hecho:** acepta `maze_seed`, `split`, `rows` y `cols`; siembra también el ruido del LiDAR para que el episodio sea reproducible.

- [x] **C3. Implementar la observación**
  Concatena: LiDAR de 72 sectores × 4 fotogramas apilados + distancia a meta (normalizada) + sin/cos del ángulo + acción anterior (v, ω).
  **Listo cuando:** el tamaño es 72×4 + 3 + 2 = 293 valores y todos están acotados.
  **Hecho:** índices `0:288` LiDAR, `288` distancia normalizada, `289:291` sin/cos y `291:293` acción anterior.

- [x] **C4. Implementar `step(action)`**
  Escala la acción, la aplica, avanza la simulación hasta el siguiente ciclo de control (p. ej. 0.1–0.2 s), lee el LiDAR y calcula recompensa y fin de episodio.
  **Listo cuando:** `env.step(env.action_space.sample())` devuelve `obs, reward, terminated, truncated, info`.
  **Hecho:** cada paso dura 1/5.5 s = 0.182 s; la física corre a 240 Hz con acumulador.

- [x] **C5. Detectar colisión y llegada a meta**
  Colisión: `getContactPoints` con paredes, o distancia LiDAR mínima < umbral. Meta: distancia < radio de tolerancia.
  **Listo cuando:** al chocar el episodio termina; al llegar a la meta termina como éxito.
  **Hecho:** colisión por contactos con las paredes; meta a 0.15 m del centro de la celda.

- [x] **C6. Implementar la recompensa v1 (simple)**
  Solo: +100 meta, −50 colisión, −0.01 por paso, y progreso hacia la meta. Más adelante añadirás el resto.
  **Listo cuando:** puedes imprimir la recompensa por paso y tiene sentido (sube al acercarse).
  **Hecho:** +100 meta, −50 colisión, −0.01 por paso y `+10 × (distancia_anterior − distancia)`. En el Bloque E (E6) se ajustó a v2: `−0.05` por paso y `−20` por timeout para evitar que la política se quedara quieta.

- [x] **C7. Pasar `check_env` de Stable-Baselines3**
  `from stable_baselines3.common.env_checker import check_env; check_env(env)`.
  **Listo cuando:** no aparece ningún error ni advertencia grave.
  **Hecho:** `check_env` pasa sin errores.

- [x] **C8. Medir velocidad de la simulación**
  Cronometra cuántos pasos por segundo corre el entorno en modo `DIRECT`.
  **Listo cuando:** tienes el número anotado (objetivo ≥ 500 pasos/s por entorno; si es menor, reduce rayos o simplifica colisiones).
  **Hecho:** **~80–170 pasos/s** por entorno con 720 rayos y física a 240 Hz, según la carga de CPU (la última verificación midió 173 pasos/s). El objetivo de 500 pasos/s no se alcanza todavía; para el primer entrenamiento se compensa con varios entornos en paralelo. Optimizaciones pendientes: bajar la física a 120 Hz, reducir rayos o simplificar colisiones.

---

## BLOQUE D — Línea base (Semana 2)

- [x] **D1. Implementar política aleatoria**
  Ejecuta 50 episodios con acciones aleatorias.
  **Listo cuando:** tienes el éxito medio (esperable ≈ 0 %).
  **Hecho:** `RandomPolicy` en `eval/policies.py`; **0 % de éxito** y 100 % de colisiones en 50 episodios 5x5.

- [x] **D2. Implementar el seguidor de pared**
  Usa el LiDAR: mantén la pared derecha a distancia constante y gira en esquinas.
  **Listo cuando:** resuelve ≥ 90 % de laberintos pequeños.
  **Hecho:** `WallFollower` en `eval/policies.py`; **99 % de éxito en 100 laberintos 3x3**, 90 % en 4x4 y 80 % en 5x5, siempre con 0 % de colisiones. En 5x5 el 20 % restante son timeouts: los bucles abiertos pueden atrapar una regla de pared pura aunque se cambie de pared con la maniobra de escape.

- [x] **D3. Medir la línea base**
  Corre 100 laberintos de val; guarda éxito, pasos promedio y colisiones.
  **Listo cuando:** existe una tabla `baseline_results.csv`.
  **Hecho:** `logs/baseline_results.csv` con 50 episodios aleatorios y 100 del seguidor de pared en val 5x5. Resumen: pared **80 % éxito**, 0 % colisiones, 20 % timeout, 506.3 pasos de media; aleatoria 0 % éxito.

- [x] **D4. Grabar un video o gráfica de trayectoria**
  Dibuja el camino del robot sobre el laberinto con matplotlib.
  **Listo cuando:** hay una imagen guardada de una trayectoria exitosa.
  **Hecho:** `logs/block_d_trajectory.png` (5x5, semilla 10003) y versiones 3x3/4x4.

---

## BLOQUE E — Primer entrenamiento (Semana 3)

- [x] **E1. Preparar un nivel 1 muy fácil**
  Pasillo recto con la meta al final.
  **Listo cuando:** el entorno puede generarse con un parámetro `level=1`.
  **Hecho:** `MazeEnv(level=1)` genera un pasillo de 1×4 celdas con salida al este; también existen `level=2` (curva en L) y `level=3` (3×3 fácil con dos giros y avance monótono a la meta) en `sim/maze_generator.py`. El 3×3 serpentino `fixed_maze` se conserva para las pruebas del Bloque B y para el currículo del Bloque F.

- [x] **E2. Escribir `train_ppo.py` con PPO**
  Configura red 2×128, `SubprocVecEnv` con 4 entornos y `VecNormalize` (usa los hiperparámetros del documento 01).
  **Listo cuando:** el script arranca y muestra el log de entrenamiento.
  **Hecho:** `train/train_ppo.py` usa red `[128, 128]`, 4 entornos, `VecNormalize`, reanudación con modelo + estadísticas y guardado final.

- [x] **E3. Activar TensorBoard y checkpoints**
  Guarda un checkpoint cada ~100 000 pasos y registra la recompensa media.
  **Listo cuando:** abres TensorBoard (`tensorboard --logdir logs/`) y ves las curvas.
  **Hecho:** eventos en `logs/tensorboard/`, checkpoints en `models/level1/checkpoints/` a 100k y 200k pasos (con `VecNormalize`) y un `Monitor` CSV por entorno.

- [x] **E4. Entrenar en nivel 1**
  Entrena unos 200 000–500 000 pasos.
  **Listo cuando:** el éxito en nivel 1 es ≥ 90 %.
  **Hecho:** 200 704 pasos en 686 s (~292 pasos/s); evaluación de 100 episodios: **100 % de éxito**, 0 % colisiones, 26 pasos de media.

- [x] **E5. Mirar trayectorias, no solo números**
  Genera 5 trayectorias de la política entrenada.
  **Listo cuando:** has revisado que el robot hace lo que debe (no "trampas" como girar sin parar).
  **Hecho:** `logs/block_e_trajectory_{1..5}.png`; las cinco muestran avance recto y centrado, sin giros ni óscilaciones.

- [x] **E6. Ajustar la recompensa si hace falta**
  Si oscila, sube la penalización por giro; si se pega a la pared, añade la penalización por cercanía; si se queda quieto, sube la penalización por tiempo.
  **Listo cuando:** el comportamiento es limpio y estable.
  **Hecho:** el nivel 1 quedó limpio con la recompensa v1 (0 % colisiones, 4.7 rad de giro total, 26 pasos). En el nivel 3 la política aprendía a quedarse quieta para evitar la colisión; se subió el coste del paso a `-0.05` y se añadió `-20` por timeout (recompensa v2). Con v2 el nivel 3 converge en ~150k pasos sin giros descontrolados (7.6 rad totales, 0.71 rad máximos en un paso).

- [x] **E7. Subir a niveles 2 y 3**
  Una curva, luego laberinto 3×3. Reentrena partiendo del modelo anterior.
  **Listo cuando:** ≥ 50 % de éxito en laberintos 3×3 fáciles (**hito de la Semana 3**).
  **Hecho:** nivel 2 (curva en L): **100 % de éxito**, 0 % colisiones, 12 pasos. Nivel 3 (3×3 fácil con dos giros y avance monótono): **100 % de éxito**, 0 % colisiones, 25.9 pasos. Ambos se entrenaron desde cero porque la normalización de observaciones cambia con el mapa; el 3×3 serpentino se reserva para el Bloque F con bono de exploración.

---

## BLOQUE F — Curriculum y robustez (Semana 4)

- [x] **F1. Implementar el currículo**
  Niveles: recto → 1 curva → 3×3 → 5×5 → 8×8 con loops. Sube de nivel cuando el éxito supera 80 % sobre los últimos 100 episodios.
  **Listo cuando:** el nivel sube solo durante el entrenamiento.
  **Hecho:** `train/train_ppo.py --curriculum` evaluó 100 semillas por nivel y avanzó automáticamente hasta el 5×5.

- [ ] **F2. Añadir bono de exploración**
  Cuadrícula interna del episodio; +0.05 al visitar una celda nueva.
  **Listo cuando:** se ve que el robot sale de los callejones más seguido.
  **Avance:** el entorno premia la primera visita a cada celda. En 5×5 y 8×8, la recompensa de progreso sigue los pasillos transitables. Falta medir el efecto por separado.

- [x] **F3. Añadir penalizaciones restantes**
  Cercanía a pared, giro excesivo y timeout.
  **Listo cuando:** la recompensa completa del documento 01 está implementada.

- [x] **F4. Randomizar el ruido del LiDAR y los fallos**
  Sortea la desviación estándar y el % de lecturas inválidas en cada episodio.
  **Listo cuando:** los parámetros cambian de episodio en episodio (verifícalo imprimiéndolos).

- [ ] **F5. Randomizar dinámica**
  Fricción, masa, factor de velocidad de ruedas (±10 %), pequeño error de odometría y posición del LiDAR (±1 cm).
  **Listo cuando:** están implementados con rangos en `env.yaml`.
  **Avance:** hay rangos para velocidad de ruedas, error de odometría y posición del LiDAR. Masa y fricción requieren un modelo dinámico.

- [x] **F6. Añadir retardo de actuación**
  La acción se aplica 1–2 pasos tarde, al azar.
  **Listo cuando:** el retardo funciona y el entrenamiento sigue convergiendo.

- [ ] **F7. Entrenar con curriculum completo**
  Una corrida larga (o varias reanudadas desde Drive si usas Colab).
  **Listo cuando:** ≥ 80 % de éxito en laberintos medianos de validación (**hito de la Semana 4**).
  **Avance:** el mejor checkpoint de 5×5 llegó a 23/100 en validación y 4/30 en test. El 8×8 queda pendiente.

---

## BLOQUE G — Evaluación (Semana 5)

- [x] **G1. Evaluación en semillas de test**
  Corre N laberintos de **test** (semillas nunca vistas) y calcula: tasa de éxito, colisiones, pasos, tiempo medio.
  **Listo cuando:** genera una tabla en CSV.
  **Hecho:** `eval.evaluate_policy` guarda episodios, métricas y trayectorias.

- [x] **G2. Comparar con el seguidor de pared**
  Misma tabla para ambos.
  **Listo cuando:** puedes responder "¿es mejor, igual o peor que la línea base y por qué?".
  **Hecho:** el CSV de `--compare-wall` usa la misma semilla por política. En niveles 1–3, PPO igualó el éxito del seguidor de pared y tomó más pasos.

- [x] **G3. Analizar fallos**
  Grafica las 10 peores trayectorias y clasifica los fallos (callejón, esquina, oscilación, timeout).
  **Listo cuando:** tienes una lista priorizada de los tipos de fallo.
  **Hecho:** la primera evaluación de 5×5 encontró 21 colisiones en celdas de esquina, 7 junto a pared y 1 en un callejón. Los CSV y las 10 trayectorias están en `VELORA-rl/logs/windows_check`.

- [ ] **G4. Ablaciones cortas (opcional si hay tiempo)**
  Probar: con/sin frame stacking, con/sin bono de exploración. 1 corrida corta cada una.
  **Listo cuando:** tienes una tabla de comparación.

- [x] **G5. Elegir el mejor modelo de los niveles validados**
  Guarda `models/best_policy.zip` y `models/vecnormalize.pkl`.
  **Listo cuando:** ambos archivos están versionados y anotados con su métrica.
  **Hecho:** el par guardado corresponde al nivel 3 fijo y completó 30/30 episodios de test sin colisiones.

---

## BLOQUE H — Exportación (Semana 5–6)

- [x] **H1. Exportar a ONNX**
  `export_onnx.py`: extrae la red de la política y exporta con `torch.onnx.export`. Incluye solo la parte determinista (acción media).
  **Listo cuando:** se genera `policy.onnx`.

- [x] **H2. Verificar paridad**
  `test_onnx_parity.py`: compara salidas PyTorch vs. ONNX con 1000 observaciones.
  **Listo cuando:** diferencia máxima < 1e-5.

- [x] **H3. Exportar las estadísticas de normalización**
  Guarda media y varianza de `VecNormalize` en un `.json` o `.npz`.
  **Listo cuando:** puedes aplicar la normalización a mano y obtener la misma salida que en el entrenamiento.

- [x] **H4. Escribir `policy_runner.py`**
  Carga ONNX, aplica la normalización, devuelve (v, ω) escalados.
  **Listo cuando:** corre una observación de ejemplo y devuelve valores razonables.

- [x] **H5. Probar el ONNX dentro del simulador**
  Reemplaza la política de SB3 por `policy_runner.py` en el entorno.
  **Listo cuando:** el éxito en sim es igual al de antes (± 2 %).

- [ ] **H6. Medir latencia en la Raspberry Pi**
  Ejecuta 1000 inferencias en la Pi.
  **Listo cuando:** latencia media < 10 ms.

---

## BLOQUE I — Sim-to-real (Semanas 6–7)

- [ ] **I1. Actualizar el simulador con parámetros reales**
  Copia a `robot.yaml` lo medido en el robot: velocidad máxima real, aceleración, retardo, ruido, posición del LiDAR.
  **Listo cuando:** el sim refleja el robot real.

- [ ] **I2. Probar con datos LiDAR reales (offline)**
  Pasa las capturas del robot por `preprocess.py` y por la política.
  **Listo cuando:** las acciones sugeridas tienen sentido (gira hacia el espacio libre).

- [ ] **I3. Prueba con ruedas elevadas**
  El robot en el aire; mueve objetos frente al LiDAR y observa las ruedas.
  **Listo cuando:** las ruedas reaccionan en la dirección correcta.

- [ ] **I4. Prueba en pasillo recto**
  **Listo cuando:** avanza sin chocar 10 de 10 veces.

- [ ] **I5. Prueba con una curva y luego con una T**
  **Listo cuando:** completa cada una ≥ 8 de 10 veces.

- [ ] **I6. Prueba en laberinto real**
  10 intentos; registra éxito, colisiones y tiempo.
  **Listo cuando:** ≥ 60 % de éxito (meta del proyecto).

- [ ] **I7. Reentrenar/afinar si hace falta**
  Ajusta los parámetros del sim con las diferencias observadas y reentrena unos pasos.
  **Listo cuando:** la nueva política mejora en el laberinto real.

---

## BLOQUE J — Cierre (Semana 8)

- [ ] **J1. Informe final** con método, resultados, gráficas y lecciones aprendidas.
- [ ] **J2. README reproducible** (cómo instalar, entrenar, evaluar y exportar).
- [ ] **J3. Video demo** del robot resolviendo el laberinto.
- [ ] **J4. Respaldo** de modelos, configs y logs.

---

## Resumen de hitos

| Semana | Hito verificable |
|---|---|
| 1 | `robot.yaml` y repo listos (A1–A6) |
| 2 | Entorno Gymnasium + seguidor de pared (B, C, D) |
| 3 | PPO ≥ 50 % en 3×3 (E7) |
| 4 | ≥ 80 % en medianos con ruido y retardo (F7) |
| 5 | Evaluación + ONNX validado (G, H1–H3) |
| 6 | Política corriendo en la Pi y en pasillo (H4–H6, I3–I5) |
| 7 | Laberinto real ≥ 60 % (I6–I7) |
| 8 | Informe, README y demo (J) |

# Parte 1 — Modelo de navegación con Aprendizaje por Refuerzo (PyBullet)

> Proyecto: algoritmo de navegación en laberintos continuos desconocidos, con robot real y sensor LiDAR (SLAMTEC RPLIDAR A1M8).
> Plazo: **1–2 meses (8 semanas)** · Cómputo: **solo CPU / Google Colab**.
> Este documento va de la mano con `02_robot_arquitectura_armado.md`. Las fechas de ambos están sincronizadas (ver sección 12).

---

## 1. Objetivo y alcance

**Objetivo:** entrenar en simulación una política que, usando únicamente lecturas LiDAR (y odometría), navegue un laberinto continuo que nunca ha visto, evite colisiones y llegue a la salida; luego desplegarla en el robot físico.

**Dentro del alcance**
- Simulador PyBullet con robot diferencial, LiDAR 2D simulado y laberintos generados proceduralmente.
- Entrenamiento con PPO (Stable-Baselines3) en CPU.
- Domain randomization para reducir la brecha sim-to-real.
- Exportación a ONNX para inferencia en el robot.
- Línea base clásica (seguidor de pared / reactivo) para comparar y como respaldo de seguridad.

**Fuera del alcance (por el plazo)**
- SLAM completo, visión, múltiples robots, laberintos 3D o con desniveles.
- Comparación extensa de algoritmos (solo si sobra tiempo: SAC como experimento opcional).

**Criterios de éxito (propuestos, ajustables)**

| Métrica | Simulación (laberintos no vistos) | Robot real |
|---|---|---|
| Tasa de éxito (llega a la meta) | ≥ 80 % | ≥ 60 % en 10 intentos |
| Colisiones por episodio | < 0.2 | < 1 (toques leves) |
| Tiempo vs. seguidor de pared | ≤ 1.5× | ≤ 2× |

---

## 2. Decisiones abiertas (confirmar cuanto antes)

1. **¿Cómo sabe el robot dónde está la salida?** Se asume por defecto la **variante A**: el robot recibe el vector relativo a la meta (distancia y ángulo) calculado con odometría, pero **no conoce el mapa**. Alternativa **variante B**: la salida no se conoce y el robot debe explorar hasta detectarla (más difícil; requiere memoria/recurrencia). Recomendación para 8 semanas: **A**, dejar B como extensión.
2. **Acciones continuas vs. discretas.** Por defecto: continuas (v, ω). Si el entrenamiento no converge en 2 semanas, pasar a 5 acciones discretas.
3. **Ancho de pasillo y tamaño del robot.** Define toda la escala del simulador; se fija en la Fase 0 junto con el documento del robot.

---

## 3. Stack técnico

| Componente | Elección | Motivo |
|---|---|---|
| Simulador | PyBullet (modo `DIRECT` para entrenar, `GUI` para depurar) | Ligero, corre en CPU/Colab |
| Interfaz RL | Gymnasium | Estándar, compatible con SB3 |
| Algoritmo | PPO (Stable-Baselines3) | Estable, buena en CPU, pocas sensibilidades |
| Red | MLP 2×128 (tanh) | Pequeña → inferencia trivial en Raspberry Pi |
| Paralelismo | `SubprocVecEnv` (4–8 entornos; Colab tiene ~2 vCPU) | Más muestras por segundo |
| Exportación | PyTorch → ONNX → `onnxruntime` | Despliegue ligero en el robot |
| Registro | TensorBoard (o Weights & Biases) | Curvas y comparación de corridas |

Instalación base (Colab/local):
```bash
pip install pybullet gymnasium stable-baselines3[extra] onnx onnxruntime numpy matplotlib tensorboard
```

---

## 4. Estructura del repositorio

```
maze-rl/
├── README.md
├── requirements.txt
├── configs/
│   ├── robot.yaml          # dimensiones, velocidades, LiDAR (compartido con el robot real)
│   ├── env.yaml            # tamaño laberinto, recompensas, rango LiDAR
│   └── train_ppo.yaml      # hiperparámetros
├── sim/
│   ├── maze_generator.py   # laberintos procedurales
│   ├── robot_urdf/         # URDF del robot diferencial
│   ├── lidar.py            # rayTestBatch + ruido
│   └── maze_env.py         # Gymnasium env
├── train/
│   ├── train_ppo.py
│   ├── curriculum.py
│   └── callbacks.py
├── eval/
│   ├── policies.py         # aleatoria + seguidor de pared
│   ├── evaluate_baselines.py
│   ├── verify_block_d.py   # verificación D1-D4
│   └── render_episode.py   # video / trayectorias (pendiente)
├── export/
│   ├── export_onnx.py
│   └── test_onnx_parity.py # verifica que ONNX == PyTorch
├── models/                 # checkpoints versionados
├── logs/
└── notebooks/colab_train.ipynb
```

> Regla: **`configs/robot.yaml` es la única fuente de verdad** de las dimensiones del robot. El simulador y el firmware leen los mismos valores.

---

## 5. Diseño del entorno

### 5.1 Robot en simulación
- Diferencial de 4 ruedas (2 por lado, *skid-steering*); parámetros desde `robot.yaml` (radio de rueda, separación entre ruedas, batalla, velocidad máxima lineal y angular, aceleración máxima).
- Controlar la velocidad de las ruedas con `setJointMotorControl2` (VELOCITY_CONTROL) o, para mayor velocidad de simulación, un modelo cinemático simple con colisiones de PyBullet.
- El LiDAR se ancla al link `lidar_link` del URDF, con el origen en el plano de escaneo (0.102 m), para que los rayos sigan la posición y la inclinación reales del robot.

### 5.2 LiDAR simulado
- Usar `p.rayTestBatch` con **720 rayos** en 360° (0.5° por rayo) desde la pose de `lidar_link`.
- **Simular lo que entrega el RPLIDAR A1M8 real:** barrido típico de **5.5 Hz** (1–10 Hz), rango de 0.15 m a 12 m (recorte de simulación 3 m), 8000 muestras/s y ~1450 puntos por vuelta.
- Ruido calibrado con el A1M8: `sigma(d) = 5 mm + 1% de d`, cuantizado a 0.5 mm, con un 2 % de lecturas inválidas (`NaN`).
- **Reducción de dimensión para la política:** agrupar la vuelta completa en **72 sectores de 5°**, tomando el **mínimo** de cada sector (más seguro para evitar choques) y recortando a un rango máximo (p. ej. 3 m) normalizado a [0,1].

### 5.3 Observación
```
obs = [ lidar_72 (x frames apilados: 4),
        distancia_a_meta_norm, sin(ángulo_meta), cos(ángulo_meta),
        v_prev, w_prev ]
```
Apilar 4 fotogramas da noción de movimiento/memoria corta sin necesidad de red recurrente.

### 5.4 Acción
- Continua: `a = [v, ω]` en [-1, 1], escalada a límites reales de `robot.yaml`. Limitar aceleración (suavizado) para evitar políticas "temblorosas" que fallan en hardware.
- **Frecuencia de control:** **5.5 Hz**, sincronizada con el barrido del A1M8. Esto es clave: si se entrena a 30 Hz y el robot corre a 5.5 Hz, no funcionará.

### 5.5 Recompensa (punto de partida)

| Término | Valor | Nota |
|---|---|---|
| Llegar a la meta | +100 | Termina episodio |
| Colisión | −50 | Termina episodio |
| Progreso hacia la meta | +k·(d_prev − d_actual) | Pequeño; puede atrapar en callejones |
| Bono de exploración | +0.05 por celda nueva visitada (cuadrícula interna del episodio) | Evita quedarse en trampas locales |
| Penalización por cercanía a pared | −c si min(LiDAR) < umbral | Margen de seguridad |
| Penalización por tiempo | −0.01 por paso | Fomenta eficiencia |
| Penalización por giro excesivo | −0.01·|ω| | Reduce oscilaciones |
| Timeout | −10 | Máx. pasos (p. ej. 1000) |

> Calibrar con pruebas cortas. El error más común es que el progreso euclídeo domine y el robot se quede pegado a una pared que apunta a la meta.

### 5.6 Generación de laberintos
- Algoritmo: *recursive backtracker* / DFS sobre cuadrícula, ensanchando pasillos a la escala real y añadiendo ruido (paredes con grosor y pequeños ángulos) para que sea "continuo".
- Añadir *loops* (abrir algunas paredes) para evitar laberintos perfectos (único camino).
- Semillas fijas para: **train**, **val** y **test** (laberintos de test jamás vistos en entrenamiento).
- Construir paredes con `createMultiBody` (cajas); cachear colisiones para velocidad.

---

## 6. Plan por fases

### Fase 0 — Definiciones (Semana 1)
- [x] Fijar especificaciones físicas con el documento del robot: radio del robot, ancho de pasillo (recomendado ≥ 2.5× el diámetro del robot), velocidades máximas.
- [x] Crear repo y `configs/robot.yaml`.
- [x] Decidir variante de meta (A/B) y tipo de acción.
- [x] Entregable: `robot.yaml` aprobado + repo inicializado.

### Fase 1 — Simulador base (Semanas 1–2)
- [x] URDF del robot y movimiento diferencial correcto.
- [x] LiDAR con `rayTestBatch`, verificación visual (dibujar rayos en GUI).
- [x] Generador de laberintos con semillas.
- [x] Gymnasium env con `reset/step`; pasar `check_env` de SB3.
- [x] Política aleatoria y seguidor de pared funcionando (línea base).
- [x] Entregable: gráfica de trayectoria del seguidor de pared (`logs/block_d_trajectory.png`); medición de ~80–170 pasos/s por entorno según la carga de CPU.

### Fase 2 — Primer entrenamiento (Semana 3)
- [x] PPO sobre laberintos pequeños y fáciles (pocas curvas).
  **Hecho:** `train/train_ppo.py` con red 2×128, 4–8 entornos y `VecNormalize`; niveles 1 (pasillo recto), 2 (curva en L) y 3 (3×3 fácil con dos giros).
- [x] Ajustar recompensa mirando trayectorias, no solo la curva de recompensa.
  **Hecho:** nivel 1 limpio con v1; en nivel 3 se subió el coste del paso a `-0.05` y se añadió `-20` por timeout (v2) para eliminar la política de “quedarse quieto”.
- [x] Entregable: política que llega a la meta ≥ 50 % en laberintos fáciles.
  **Hecho:** 100 % de éxito en los tres niveles (100 episodios de validación cada uno), 0 % de colisiones.

### Fase 3 — Curriculum y robustez (Semana 4)
- [ ] **Curriculum:** (1) pasillo recto → (2) una curva → (3) laberinto 3×3 → (4) 5×5 → (5) 8×8 con loops. Avanzar de nivel cuando éxito > 80 %.
- [ ] **Domain randomization:** ruido LiDAR, dropouts, fricción, masa, retardo de acción (1–2 pasos), ligera variación del radio/posición del LiDAR, deslizamiento de ruedas, error de odometría (deriva).
- [ ] Entregable: modelo con ≥ 80 % éxito en test de laberintos medianos.

### Fase 4 — Evaluación y mejora (Semana 5)
- [ ] `evaluate.py` sobre 100–200 laberintos no vistos; tabla de métricas vs. línea base.
- [ ] Análisis de fallos (¿callejones? ¿esquinas? ¿oscilación?) y ajustes puntuales.
- [ ] Comparar 2–3 variantes (con/sin apilado, con/sin bono de exploración) — **ablation** corta.
- [ ] Entregable: reporte de métricas + mejor checkpoint.

### Fase 5 — Exportación e integración (Semana 5–6)
- [ ] `export_onnx.py` y `test_onnx_parity.py` (diferencia máx. < 1e-5 con PyTorch).
- [ ] Medir latencia de inferencia en la Raspberry Pi (objetivo < 10 ms).
- [ ] Módulo de preprocesamiento **idéntico** en sim y robot (misma función de binning/normalización — compartir el archivo).
- [ ] Grabar datos reales del LiDAR y reproducirlos en la política (prueba "offline").
- [ ] Entregable: ONNX corriendo en el robot en modo "dry-run" (sin motores).

### Fase 6 — Sim-to-real (Semanas 6–7)
- [ ] Pruebas con ruedas elevadas, luego en pasillo recto, luego curvas, luego laberinto real.
- [ ] Ajustar: ganancia de velocidad, retardo, ruido y rango en sim según lo observado en real; re-entrenar/afinar (fine-tune) con parámetros corregidos.
- [ ] Mantener el **seguidor de pared como modo de rescate** y un botón/comando de parada de emergencia.
- [ ] Entregable: video de ≥ 10 intentos en laberinto real con métricas.

### Fase 7 — Cierre (Semana 8)
- [ ] Informe final, README reproducible, video demo, limpieza del repo.
- [ ] Semana de colchón para imprevistos.

---

## 7. Hiperparámetros iniciales (PPO)

```yaml
policy: MlpPolicy
net_arch: [128, 128]
n_envs: 4            # ajustar a vCPU disponibles
n_steps: 1024
batch_size: 256
n_epochs: 10
gamma: 0.99
gae_lambda: 0.95
clip_range: 0.2
ent_coef: 0.005      # sube a 0.01 si hay colapso de exploración
learning_rate: 3e-4  # con decaimiento lineal
total_timesteps: 3_000_000   # por etapa de curriculum, ajustar
normalize_observations: true  # VecNormalize (guardar estadísticas para el robot)
```

> **Importante:** si usas `VecNormalize`, **guarda la media/varianza** y aplícalas igual en el robot; si no, la política fallará aunque el ONNX sea correcto.

Esquema mínimo de entrenamiento:
```python
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

env = SubprocVecEnv([make_env(seed=i) for i in range(4)])
env = VecNormalize(env, norm_obs=True, norm_reward=True)
model = PPO("MlpPolicy", env, tensorboard_log="logs/", verbose=1,
            policy_kwargs=dict(net_arch=[128, 128]))
model.learn(total_timesteps=3_000_000)
model.save("models/ppo_stage1"); env.save("models/vecnorm_stage1.pkl")
```

---

## 8. Estimación de cómputo (solo CPU/Colab)

- Meta realista: **1 500–4 000 pasos/segundo** en total con 4 entornos en modo `DIRECT`.
- 3 M pasos ≈ 15–30 min en el mejor caso; con laberintos grandes puede ser 1–2 h por etapa.
- Colab: sesiones se cortan → **guardar checkpoints cada ~100 k pasos** en Google Drive y soportar reanudación.
- Reducir costo: menos rayos en simulación (p. ej. 180 y luego agrupar), laberintos pequeños al inicio, evitar GUI en entrenamiento.

---

## 9. Brecha sim-to-real: checklist

- [ ] Frecuencia de control igual a la del LiDAR real (5.5 Hz con el A1M8).
- [ ] Preprocesamiento (binning por mínimo, clip, normalización) idéntico.
- [ ] Mismo orden y sentido angular de rayos (0° al frente, sentido antihorario). **Verificarlo en el RPLIDAR real**, que gira en sentido horario.
- [ ] Lecturas inválidas del RPLIDAR (0 o `inf`) tratadas igual que en sim.
- [ ] Límites de velocidad/aceleración realistas (medidos en el robot).
- [ ] Retardo de actuación y deriva de odometría randomizados.
- [ ] Mismas estadísticas de normalización (`VecNormalize`).
- [ ] Fallback seguro: si el LiDAR deja de responder o hay objeto < distancia mínima → parar.

---

## 10. Experimentos y registro

Para cada corrida guardar: commit, semilla, `configs/*`, curvas, checkpoint, métricas de test. Nombrar corridas `YYYYMMDD_etapa_variante`. Ablations sugeridas (cortas): apilado de frames (1 vs 4), bono de exploración (sí/no), ruido LiDAR (bajo/alto), acción continua vs. discreta.

---

## 11. Riesgos y mitigaciones

| Riesgo | Prob. | Mitigación |
|---|---|---|
| El entrenamiento no converge | Media | Reducir problema (curriculum), recompensa más simple, pasar a acciones discretas |
| Política se queda en callejones | Alta | Bono de exploración, frame stacking, variante de memoria (GRU) como plan B |
| Sim-to-real falla | Alta | Domain randomization, datos LiDAR reales, seguidor de pared como respaldo |
| Colab corta la sesión | Alta | Checkpoints en Drive, reanudación |
| Deriva de odometría arruina la meta relativa | Media | Fusionar IMU, episodios cortos, meta definida por zonas, o variante B |
| Retrasos en hardware | Media | Ordenar piezas en Semana 1; avanzar sim en paralelo |

---

## 12. Cronograma sincronizado (8 semanas)

| Sem | Modelo RL (este doc) | Robot (doc 02) |
|---|---|---|
| 1 | Fase 0 + inicio simulador | Fase 0: specs y **compra de piezas** |
| 2 | Simulador + línea base | Llegada de piezas, chasis, electrónica base |
| 3 | Primer entrenamiento | Motores + encoders + odometría calibrada |
| 4 | Curriculum + randomization | LiDAR integrado y leyendo en Raspberry Pi |
| 5 | Evaluación, exportar ONNX | Software completo, seguidor de pared real |
| 6 | Integración + sim-to-real | Pruebas de campo con modelo |
| 7 | Ajuste fino | Pruebas en laberinto real |
| 8 | Informe final | Demo y documentación |

---

## 13. Referencias útiles
- Documentación PyBullet (Quickstart Guide) — `rayTestBatch`, URDF, control de juntas.
- Stable-Baselines3 — guía de PPO, `VecNormalize`, callbacks.
- Gymnasium — API de entornos personalizados.
- Documentación `onnxruntime` — inferencia en ARM.

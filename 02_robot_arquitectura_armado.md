# Parte 2 — Arquitectura y armado del robot (prototipo real)

> Proyecto: robot navegador de laberintos continuos con LiDAR (SLAMTEC RPLIDAR A1M8) que ejecuta el modelo entrenado en PyBullet.
> Plazo: **8 semanas**, sincronizado con `01_modelo_rl_pybullet.md`.

---

## 1. Objetivo y requisitos

**Objetivo:** construir un robot diferencial compacto, estable y bien instrumentado que ejecute en tiempo real la política entrenada y sea capaz de resolver un laberinto físico.

**Requisitos funcionales**
- LiDAR 360° con vista despejada.
- Odometría confiable (encoders + IMU opcional).
- Inferencia del modelo a bordo (< 10 ms) a 5.5 Hz.
- Parada de emergencia y modo de rescate (seguidor de pared).
- Telemetría y registro de datos para depurar y reentrenar.

**Requisitos no funcionales**
- Autonomía ≥ 45 min por carga.
- Costo contenido; piezas fáciles de conseguir (3D/acrílico, módulos comunes).
- Dimensiones coherentes con `configs/robot.yaml` (fuente de verdad compartida con el simulador).

---

## 2. Decisiones abiertas

1. **Cómputo a bordo (no decidido aún).** Comparación:

| Opción | Pros | Contras | Recomendación |
|---|---|---|---|
| Raspberry Pi 4B (2–4 GB) | Corre `onnxruntime`, driver RPLIDAR en Python/ROS 2, Wi-Fi para telemetría | Consumo ~3–6 W, necesita buena fuente 5 V | **Recomendada** |
| Raspberry Pi 5 | Más potencia | Pide 5 V/5 A, más calor, más caro; innecesario para MLP pequeño | Solo si ya la tienes |
| ESP32 + PC por Wi-Fi | Barato y ligero | Latencia/pérdidas de red, depende de laptop | No (riesgo en pruebas reales) |
| Jetson Nano | GPU | Caro, pesado, sobredimensionado | No |

   **Arquitectura recomendada: dos niveles.** Raspberry Pi (percepción + política) + microcontrolador (ESP32 / Raspberry Pi Pico / Arduino) para control de motores en tiempo real y lectura de encoders. Separa lo "pesado" de lo "crítico en tiempo".

2. **Modelo de LiDAR (decidido):** SLAMTEC **RPLIDAR A1M8**. Rango de 0.15 m a 12 m (A1M8-R5; 6 m en R4 y anteriores), barrido típico de 5.5 Hz (1–10 Hz), 8000 muestras/s, UART 3.3 V TTL a 115200 bps, 5 V y ~500 mA. El plano de escaneo se monta a 0.102 m sobre el suelo.

3. **Alimentación y chasis:** definidos en la Fase 0 (sección 5).

---

## 3. Arquitectura del sistema

```
┌─────────────┐ USB/UART ┌─────────────────────────────┐
│  RPLIDAR    │─────────▶│      Raspberry Pi           │
│   A1M8      │          │ ┌─────────────────────────┐ │
└─────────────┘          │ │ lidar_node  (lectura)   │ │
                         │ │ preproc     (72 bins)   │ │
┌─────────────┐  I2C     │ │ policy_node (ONNX)      │ │
│    IMU      │─────────▶│ │ safety_node (e-stop)    │ │
└─────────────┘          │ │ telemetry / logging     │ │
                         │ └──────────┬──────────────┘ │
                         └────────────┼────────────────┘
                              UART/USB│ (v, ω)  ▲ odometría
                         ┌────────────▼────────┴───────┐
                         │ Microcontrolador (ESP32/Pico)│
                         │  PID de ruedas + encoders    │
                         └───────┬──────────────┬──────┘
                          ┌──────▼─────┐  ┌─────▼──────┐
                          │ Driver motor│  │ Driver motor│
                          └──────┬─────┘  └─────┬──────┘
                              Motor L        Motor R
```

**Flujo en cada ciclo (5.5 Hz):** LiDAR → preprocesamiento (idéntico al de simulación) → observación (con odometría y meta relativa) → política ONNX → (v, ω) → microcontrolador → PID de velocidad de ruedas.

**Responsabilidades**
- *Microcontrolador:* lazo PID de velocidad a 50–100 Hz, lectura de encoders, watchdog (si no recibe comandos en 300 ms → detiene motores), reporta ticks.
- *Raspberry Pi:* todo lo demás; calcula odometría (o la recibe), ejecuta la política, registra datos.

---

## 4. Lista de materiales (BOM) sugerida

| Componente | Opción recomendada | Notas |
|---|---|---|
| Computador | Raspberry Pi 4B 4 GB + microSD 32 GB (clase A1) | Disipador/ventilador pequeño |
| Microcontrolador | ESP32 DevKit o Raspberry Pi Pico | Control en tiempo real |
| LiDAR | SLAMTEC RPLIDAR A1M8 con adaptador USB | Montaje superior a 0.102 m, sin obstáculos; 5.5 Hz |
| Motores | 2× motorreductores con encoder (N20 con encoder magnético, o motores TT con encoder) | Ratio para ~0.3–0.5 m/s; torque suficiente |
| Driver de motor | TB6612FNG o DRV8833 | Evitar L298N (pierde mucho voltaje) |
| IMU | MPU6050 o BNO055 (BNO055 da orientación fusionada) | Mejora estimación de giro |
| Baterías | 2S Li-ion 18650 (7.4 V) + BMS/protección | Cargador adecuado |
| Reguladores | Buck 5 V ≥ 3 A (Pi) + línea separada para motores | **Evitar caídas de voltaje por picos de motores** |
| Chasis | Acrílico/impresión 3D, redondo o compacto | Ver sección 5 |
| Ruedas | 4 ruedas Ø35 × 10 mm (2 por lado), 2 motrices, sin caster | Tracción skid-steering; agarre en el piso del laberinto |
| Seguridad | Interruptor general, botón de parada, fusible | |
| Extras | Conectores, cable USB corto, tornillería, LED de estado, mini-OLED opcional | |

> Estimación de costo orientativa: **USD 150–300** según LiDAR y computador (verificar precios locales).

---

## 5. Diseño mecánico

**Reglas de diseño**
- **Chasis circular o con esquinas redondeadas**: no se atasca en paredes y su comportamiento se parece más al del modelo en simulación.
- **Diámetro objetivo: 0.20 m.** El pasillo del laberinto es de 0.60 m = 3.0× el diámetro (mínimo exigido 2.5×). Fijar este valor junto con `robot.yaml`.
- **LiDAR en la parte superior**, centrado sobre el eje de las ruedas si es posible; nada (cables, tornillos altos) dentro de su plano de escaneo a 0.102 m. Verificar que el LiDAR "ve" las paredes a su altura (paredes ≥ altura del plano de escaneo + margen).
- **Centro de gravedad bajo**, baterías abajo y centradas; 4 ruedas en configuración skid-steering, sin rueda loca.
- Medir y registrar: posición real del LiDAR respecto al centro de giro (afecta la geometría de la observación).
- Separación entre ruedas (`wheel_base`) y radio de rueda: **medir con calibre** y escribir en `robot.yaml`.

**Montaje por capas (sugerido)**
1. Capa inferior: motores, transmisión, 4 ruedas, baterías, drivers.
2. Capa media: microcontrolador, regulación de potencia, IMU.
3. Capa superior: Raspberry Pi + LiDAR (con acceso a USB y tarjeta SD).

---

## 6. Diseño eléctrico

- **Dos dominios de energía:** (a) lógica (Pi, LiDAR, microcontrolador) con buck dedicado de 5 V; (b) motores directamente de batería a través del driver. Unir **tierras** en un solo punto.
- **Corriente:** Pi ~1–1.5 A típico; RPLIDAR ~0.3–0.6 A (motor + láser, según modelo); motores según estancamiento. Dimensionar el buck con holgura (≥ 3 A).
- **Protección:** fusible, interruptor general, diodos/capacitores de desacople en motores (100 nF cerámico por motor y un capacitor electrolítico en alimentación).
- **Monitoreo de batería:** divisor de voltaje al ADC del microcontrolador; apagado seguro por bajo voltaje (protege las celdas y evita lecturas raras).
- **Comunicaciones:** Pi ↔ microcontrolador por UART/USB serie con protocolo simple (ej. paquetes con cabecera + checksum). LiDAR por USB-UART.
- Cablear con conectores (JST/Dupont firmes) y agrupar cables para no estorbar al LiDAR.

---

## 7. Arquitectura de software

### 7.1 Sistema operativo y entorno
- Raspberry Pi OS Lite (64-bit) o Ubuntu Server. Python 3.10+ con entorno virtual.
- Opción A (**recomendada por el plazo**): nodos Python simples con hilos/`asyncio`, sin ROS.
- Opción B: ROS 2 (Humble/Jazzy) + `rplidar_ros`; más ordenado pero mayor curva de aprendizaje y tiempo de instalación. Solo si ya lo dominas.

### 7.2 Estructura del repositorio
```
robot-fw/
├── README.md
├── configs/robot.yaml          # el mismo que en maze-rl
├── mcu_firmware/               # PlatformIO / Arduino
│   ├── motor_pid.cpp
│   ├── encoders.cpp
│   └── serial_protocol.cpp
├── pi/
│   ├── lidar_reader.py         # driver RPLIDAR → vuelta completa
│   ├── preprocess.py           # IDÉNTICO al de simulación (compartido)
│   ├── odometry.py             # ticks + IMU → pose
│   ├── policy_runner.py        # onnxruntime + normalización VecNormalize
│   ├── safety.py               # parada, límites, watchdog
│   ├── wall_follower.py        # modo rescate
│   ├── main.py                 # bucle principal y máquina de estados
│   └── telemetry.py            # logs CSV + streaming opcional
├── tools/
│   ├── calibrate_encoders.py
│   ├── calibrate_turn.py
│   ├── record_lidar.py         # captura datos reales para pruebas offline
│   └── replay_policy.py
├── models/                     # .onnx + estadísticas de normalización
└── logs/
```

### 7.3 Máquina de estados
`INIT → SELF_TEST → IDLE → RUN_POLICY ⇄ RESCUE_WALL_FOLLOW → STOP / ERROR`
- `SELF_TEST`: verifica LiDAR (RPM, datos), encoders, IMU, batería.
- `RUN_POLICY`: ciclo normal.
- Transición a `RESCUE`: si la política oscila, no progresa en N segundos, o se activa por comando.
- `STOP`: parada controlada; `ERROR`: parada inmediata y registro del fallo.

### 7.4 Requisitos del bucle de control
- Periodo fijo (p. ej. 100–200 ms) sincronizado con una vuelta del LiDAR; registrar *jitter*.
- Medir latencia total (LiDAR → comando) y registrarla; **debe coincidir con el retardo randomizado en simulación**.
- Si no llega una vuelta nueva a tiempo → repetir el último comando una vez y luego parar.

### 7.5 Seguridad
- Parada si distancia mínima LiDAR < umbral crítico (p. ej. 6–8 cm; ajustar a mín. del sensor).
- Watchdog en el microcontrolador (sin comandos → motores a 0).
- Límites duros de velocidad en el firmware (no confiar solo en la política).
- Botón físico de parada.

---

## 8. Calibración (antes de integrar el modelo)

1. **Encoders:** ticks por vuelta, radio efectivo de rueda; prueba de avance recto 1–2 m (medir error).
2. **Giro:** prueba de rotación 360° (calibrar `wheel_base` efectiva con el IMU/ marcas).
3. **PID de ruedas:** sintonizar para respuesta rápida sin sobreimpulso; medir curva velocidad comandada vs. real.
4. **Respuesta de velocidad:** medir aceleración máxima real y rellenar `robot.yaml`.
5. **LiDAR:** verificar orientación (0° al frente), sentido de giro, rango mínimo/máximo reales, comportamiento en paredes de distintos materiales (reflectivas, oscuras), y ocurrencia de lecturas inválidas; guardar una captura de referencia.
6. **Offset del LiDAR** respecto al centro del robot.
7. **IMU:** calibrar giroscopio (sesgo en reposo).

> Cada resultado se escribe en `robot.yaml` y se **reflecta en el simulador**: así se reduce la brecha sim-to-real.

---

## 9. Plan por fases

### Fase 0 — Definición y compras (Semana 1)
- [ ] Fijar diámetro del robot, ancho de pasillo y velocidades objetivo (junto con documento RL).
- [ ] Decidir cómputo (recomendado: Pi 4 + microcontrolador) y motores; LiDAR A1M8 ya confirmado.
- [ ] **Ordenar piezas de inmediato** (los envíos son el principal riesgo de cronograma).
- [ ] Diseñar/Modelar chasis (CAD) y definir cableado.
- [ ] Entregable: BOM final, `robot.yaml` v1, esquema de conexiones.

### Fase 1 — Ensamblaje mecánico y electrónica base (Semana 2)
- [ ] Imprimir/cortar chasis, montar motores y las 4 ruedas (sin caster).
- [ ] Alimentación con protecciones; verificar voltajes con multímetro **antes** de conectar la Pi.
- [ ] Probar motores con el microcontrolador (movimiento básico).
- [ ] Entregable: robot rueda y se detiene de forma controlada.

### Fase 2 — Control de bajo nivel (Semana 3)
- [ ] Encoders + PID de velocidad.
- [ ] Protocolo serie Pi ↔ microcontrolador + watchdog.
- [ ] Odometría; calibración de avance y giro (sección 8).
- [ ] Entregable: el robot sigue comandos (v, ω) con error pequeño y odometría validada.

### Fase 3 — Percepción LiDAR (Semana 4)
- [ ] Driver del RPLIDAR, lectura de vuelta completa, filtrado de lecturas inválidas.
- [ ] `preprocess.py` (72 sectores, mínimo por sector, recorte, normalización) — **mismo archivo que usa el simulador**.
- [ ] Captura de datos reales (`record_lidar.py`) y comparación con LiDAR simulado en un escenario similar.
- [ ] Entregable: gráfica polar en vivo y dataset real de referencia.

### Fase 4 — Software de navegación (Semana 5)
- [ ] Máquina de estados, seguridad, telemetría/logging.
- [ ] Implementar `wall_follower.py` y validarlo en un pasillo real (**primer algoritmo autónomo**; sirve de respaldo).
- [ ] `policy_runner.py` con ONNX (probar primero con un modelo de prueba y luego con el real); validar paridad con PyTorch.
- [ ] Entregable: el robot recorre un pasillo con el seguidor de pared; policy en modo "dry-run".

### Fase 5 — Integración con el modelo (Semana 6)
- [ ] Pruebas con ruedas elevadas: verificar que las acciones tienen el signo y la escala correctos.
- [ ] Pasillo recto → una curva → T → laberinto sencillo.
- [ ] Medir retardo y *jitter*; ajustar sim si difieren.
- [ ] Entregable: el robot completa un laberinto de 2–3 curvas con el modelo.

### Fase 6 — Construcción del laberinto de pruebas y validación (Semana 7)
- [ ] Armar laberinto físico (paneles de cartón pluma/MDF/PVC; altura por encima del plano LiDAR; pasillo según diseño; superficie con buen agarre).
- [ ] Diseñar 3–4 configuraciones distintas.
- [ ] ≥ 10 intentos por configuración con registro (éxito, colisiones, tiempo).
- [ ] Re-calibrar/afinar y, si es necesario, reentrenar con parámetros reales (ciclo con el doc RL).
- [ ] Entregable: tabla de resultados + videos.

### Fase 7 — Cierre (Semana 8)
- [ ] Documentación, diagramas y manual de operación/seguridad.
- [ ] Demo final y copia de respaldo (firmware, modelo, configs, logs).
- [ ] Colchón para imprevistos.

---

## 10. Plan de pruebas

| Prueba | Criterio de aprobación |
|---|---|
| Voltajes y consumo | 5 V estable ±5 % bajo carga de motores |
| Avance recto 2 m | Desvío lateral < 5 cm |
| Giro 360° | Error < 5° |
| LiDAR vs. distancia real | Error < 2 cm a 0.3–2 m |
| Latencia ciclo completo | < 150 ms promedio, jitter < 30 ms |
| Parada de emergencia | Frena en < 0.3 s |
| Pasillo con seguidor de pared | 10/10 sin choque |
| Laberinto con política | ≥ 60 % éxito (meta del proyecto) |

---

## 11. Riesgos y mitigaciones

| Riesgo | Prob. | Mitigación |
|---|---|---|
| Retraso de envíos | Alta | Comprar en Semana 1; tener alternativa local; avanzar en simulación |
| Caídas de voltaje reinician la Pi | Media | Fuentes separadas, capacitores, medir picos |
| Ruido/vibración degrada LiDAR | Media | Montaje rígido y amortiguado, filtrar lecturas |
| Superficies reflectivas/oscuras dan lecturas malas | Media | Materiales mate para paredes, calibración |
| Deriva de odometría | Media | IMU, recalibración, episodios cortos |
| Política falla en real | Alta | Rescate con seguidor de pared, domain randomization, datos reales |
| Daño de piezas/baterías | Baja | Protecciones, BMS, cargador adecuado, manejo seguro de Li-ion |

---

## 12. Seguridad y buenas prácticas

- Baterías Li-ion: usar BMS/protección, cargar supervisado, nunca dejar sin vigilancia.
- Verificar polaridad y voltajes con multímetro antes de energizar.
- RPLIDAR es láser clase 1 (seguro en uso normal); aun así, no mirar de forma directa y prolongada a componentes ópticos abiertos.
- Pruebas siempre con botón de parada accesible y primero con ruedas elevadas.

---

## 13. Cronograma sincronizado

Ver tabla de la sección 12 del documento `01_modelo_rl_pybullet.md`. **Hitos de integración clave:**
- **Fin Semana 1:** `robot.yaml` v1 congelado y piezas pedidas.
- **Fin Semana 3:** odometría y control validados → actualizar simulador con valores reales.
- **Fin Semana 4:** `preprocess.py` compartido y datos LiDAR reales disponibles.
- **Fin Semana 5:** modelo ONNX + estadísticas de normalización entregados al robot.
- **Semana 6–7:** ciclo de ajuste conjunto sim-to-real.

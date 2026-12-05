# Pasos detallados — Arquitectura y armado del robot

> Convierte `02_robot_arquitectura_armado.md` en pasos pequeños. Cada paso tiene: **qué hacer**, **por qué** y **Listo cuando…**.
> Marca con `[x]` a medida que avances. **Seguridad primero:** mide voltajes con multímetro antes de conectar la Raspberry Pi o el LiDAR.

---

## BLOQUE A — Definición y compras (Semana 1)

- [x] **A1. Fijar las dimensiones del robot**
  Decide el diámetro (15–20 cm), la separación entre ruedas, el diámetro de rueda y la velocidad objetivo (~0.2–0.4 m/s).
  *Por qué:* todo el diseño y el simulador dependen de estos números.
  **Listo cuando:** tienes los valores en un papel o en `robot.yaml` v1.
  *Hecho:* `VELORA-rl/configs/robot.yaml` (Ø 0.20 m, ruedas Ø35 mm, 0.35 m/s).

- [x] **A2. Fijar el ancho de pasillo del laberinto**
  Usa ≥ 2.5× el diámetro del robot.
  **Listo cuando:** está anotado y coincide con el documento del modelo RL.
  *Hecho:* 0.60 m = 3.0× el diámetro.

- [x] **A3. Confirmar el LiDAR**
  Elige el modelo y descarga su datasheet. Anota: rango mínimo y máximo, frecuencia de giro, voltaje, corriente, velocidad serie y orientación del cero.
  **Listo cuando:** tienes esas 6 cifras escritas.
  *Hecho:* SLAMTEC RPLIDAR A1M8: 0.15–12 m (A1M8-R5; 6 m en R4 y anteriores), 5.5 Hz (1–10 Hz), 5 V, ~500 mA, UART 3.3 V TTL a 115200 bps, giro horario; el driver publica 0° al frente y sentido antihorario.

- [ ] **A4. Elegir el computador y el microcontrolador**
  Recomendado: Raspberry Pi 4B (2–4 GB) + ESP32 o Raspberry Pi Pico.
  **Listo cuando:** decisión tomada y registrada.

- [ ] **A5. Elegir motores y driver**
  Motorreductores con encoder (N20 con encoder magnético o similares) y driver TB6612FNG/DRV8833. Verifica que el torque y las RPM den la velocidad objetivo con tus ruedas.
  *Cálculo:* `v = RPM/60 · 2π · r_rueda`.
  **Listo cuando:** el cálculo da una velocidad ≥ la objetivo con holgura.

- [ ] **A6. Elegir batería y reguladores**
  2S Li-ion 18650 con protección/BMS, buck 5 V ≥ 3 A para la lógica; motores directos de batería.
  **Listo cuando:** la lista de consumo (ver paso A7) cabe en la capacidad elegida para ≥ 45 min.

- [ ] **A7. Hacer el presupuesto de energía**
  Suma corriente de: Pi (~1.5 A), LiDAR (~0.5 A), microcontrolador, IMU, motores (promedio y pico).
  **Listo cuando:** sabes el consumo promedio y el pico, y la autonomía estimada.

- [ ] **A8. Armar la lista de materiales (BOM)**
  Incluye también tornillería, conectores, cables, interruptor, fusible, LED, capacitores (100 nF por motor, electrolítico en la alimentación).
  **Listo cuando:** la lista está completa con cantidades y precios aproximados.

- [ ] **A9. Realizar el pedido**
  *Por qué:* los envíos son el mayor riesgo del cronograma.
  **Listo cuando:** todas las piezas críticas están pedidas, con fecha estimada de llegada.

- [ ] **A10. Hacer el esquema de conexiones**
  Dibuja a mano o en una herramienta: quién se conecta con quién (pines, voltajes, tierras).
  **Listo cuando:** cada componente tiene sus conexiones claras.

---

## BLOQUE B — Diseño y construcción del chasis (Semana 2)

- [ ] **B1. Diseñar el chasis en CAD (o a mano si cortarás acrílico)**
  Forma circular/esquinas redondeadas, 3 capas: (1) motores + baterías, (2) electrónica, (3) Pi + LiDAR.
  **Listo cuando:** tienes planos con medidas de agujeros y soportes.

- [ ] **B2. Diseñar el soporte del LiDAR**
  Debe quedar arriba, rígido, centrado y con nada dentro de su plano de escaneo.
  **Listo cuando:** el diseño garantiza visión de 360° sin obstrucciones.

- [ ] **B3. Fabricar el chasis**
  Impresión 3D o corte en acrílico/MDF.
  **Listo cuando:** las piezas están listas y las medidas coinciden con el diseño.

- [ ] **B4. Montar motores y las 4 ruedas (2 por lado, sin caster)**
  **Listo cuando:** el chasis rueda sin atascarse, las cuatro ruedas apoyan y está nivelado.

- [ ] **B5. Montar baterías en la parte baja y centrada**
  *Por qué:* centro de gravedad bajo evita vuelcos y derrapes.
  **Listo cuando:** el robot no se inclina al empujarlo suavemente.

- [ ] **B6. Medir y anotar las dimensiones reales**
  Con calibre: diámetro de rueda, separación entre ruedas, offset del LiDAR respecto al centro de giro.
  **Listo cuando:** `robot.yaml` v2 actualizado con valores medidos.

---

## BLOQUE C — Electrónica de potencia (Semana 2)

- [ ] **C1. Instalar interruptor general y fusible**
  **Listo cuando:** al apagar el interruptor no llega corriente a nada.

- [ ] **C2. Probar la batería y el regulador SIN carga**
  Mide con multímetro: batería (~7.4 V) y salida del buck ajustada a **5.1 V**.
  **Listo cuando:** el buck entrega 5 V estables antes de conectar cualquier otra cosa.

- [ ] **C3. Conectar el microcontrolador y el driver**
  Sin motores todavía.
  **Listo cuando:** el microcontrolador enciende y se programa por USB.

- [ ] **C4. Conectar los motores al driver**
  Añade los capacitores de 100 nF en los terminales del motor.
  **Listo cuando:** `PWM` simple hace girar cada motor en ambos sentidos.

- [ ] **C5. Añadir monitoreo de batería**
  Divisor de voltaje al ADC del microcontrolador.
  **Listo cuando:** el voltaje leído coincide con el multímetro (±0.1 V).

- [ ] **C6. Conectar la Raspberry Pi a la fuente 5 V**
  Verifica voltaje bajo carga.
  **Listo cuando:** la Pi arranca y no aparece el aviso de bajo voltaje (rayo amarillo).

- [ ] **C7. Prueba de estrés eléctrico**
  Con la Pi encendida, activa ambos motores a máxima potencia 30 s.
  **Listo cuando:** la Pi no se reinicia y el voltaje de 5 V no cae más de 5 %.

---

## BLOQUE D — Control de bajo nivel (Semana 3)

- [ ] **D1. Leer encoders**
  Cuenta ticks con interrupciones.
  **Listo cuando:** al girar la rueda 1 vuelta a mano, los ticks coinciden con los de la hoja de datos (± 2 %).

- [ ] **D2. Calcular velocidad de cada rueda**
  Ticks por intervalo → m/s.
  **Listo cuando:** la velocidad medida es estable y coincide con la esperada.

- [ ] **D3. Implementar PID de velocidad por rueda**
  Lazo a 50–100 Hz.
  **Listo cuando:** la rueda llega a la velocidad pedida con error < 5 % y sin oscilar.

- [ ] **D4. Probar ambas ruedas juntas**
  **Listo cuando:** pedir la misma velocidad hace que el robot avance en línea razonablemente recta.

- [ ] **D5. Diseñar el protocolo serie Pi ↔ microcontrolador**
  Paquete con cabecera + v + ω + checksum. Respuesta con ticks, voltaje y estado.
  **Listo cuando:** el protocolo está documentado en el README.

- [ ] **D6. Implementar el protocolo en ambos lados**
  **Listo cuando:** desde la Pi puedes mandar (v, ω) y ver los ticks de vuelta.

- [ ] **D7. Implementar el watchdog**
  Si no llega un comando en 300 ms, motores a 0.
  **Listo cuando:** desconectas el cable y el robot se detiene.

- [ ] **D8. Implementar límites duros en el firmware**
  Velocidades y aceleraciones máximas fuera del alcance de la política.
  **Listo cuando:** pedir valores excesivos los recorta.

- [ ] **D9. Implementar la odometría en la Pi (`odometry.py`)**
  Pose (x, y, θ) a partir de los ticks.
  **Listo cuando:** puedes ver la pose en pantalla.

- [ ] **D10. Calibrar el avance**
  Recorrido recto de 2 m. Ajusta el radio efectivo de rueda.
  **Listo cuando:** error < 2 % de la distancia.

- [ ] **D11. Calibrar el giro**
  Gira 360° (varias veces) y ajusta la separación efectiva entre ruedas.
  **Listo cuando:** error < 5°.

- [ ] **D12. (Opcional) Integrar la IMU**
  Calibra el sesgo del giroscopio y fusiona con odometría para θ.
  **Listo cuando:** el giro estimado mejora frente a solo encoders.

- [ ] **D13. Actualizar `robot.yaml` con valores reales**
  Velocidad máxima, aceleración medida, retardo y radio efectivo.
  **Listo cuando:** archivo actualizado y enviado al repo del modelo RL (**hito Semana 3**).

---

## BLOQUE E — Percepción LiDAR (Semana 4)

- [ ] **E1. Preparar la Raspberry Pi**
  Instalar Raspberry Pi OS Lite 64-bit, habilitar SSH, crear entorno virtual, instalar `numpy`, `pyserial`, `onnxruntime`.
  **Listo cuando:** entras por SSH y `python -c "import onnxruntime"` funciona.

- [ ] **E2. Conectar el LiDAR por USB**
  Verifica que aparece como `/dev/ttyUSB0` y agrega tu usuario al grupo `dialout`.
  **Listo cuando:** el dispositivo es visible y accesible.

- [ ] **E3. Instalar un driver Python para el RPLIDAR**
  Usa una librería de PyPI (p. ej. `rplidar-roboticia`/`pyrplidar`, según el modelo) o implementa el protocolo.
  **Listo cuando:** la librería se importa sin errores.

- [ ] **E4. Leer una vuelta completa**
  Guarda lista de (ángulo, distancia, calidad).
  **Listo cuando:** obtienes ~300–1500 puntos por vuelta.

- [ ] **E5. Verificar orientación y sentido**
  Pon un objeto al frente del robot y mira en qué ángulo aparece. Ajusta el offset para que **0° = frente**, sentido antihorario (igual que en sim).
  **Listo cuando:** el objeto frontal aparece en 0° y el de la izquierda en +90°.

- [ ] **E6. Filtrar lecturas inválidas**
  Descartar distancia 0, calidad baja o fuera de rango.
  **Listo cuando:** el filtrado se aplica y las lecturas restantes son coherentes.

- [ ] **E7. Verificar la precisión**
  Mide paredes a 0.3, 0.5, 1 y 2 m con cinta métrica.
  **Listo cuando:** error < 2 cm.

- [ ] **E8. Probar materiales de pared**
  Cartón pluma, MDF, plástico, superficies oscuras o brillantes.
  **Listo cuando:** sabes cuáles dan lecturas confiables.

- [ ] **E9. Copiar `preprocess.py` del repo del modelo**
  **Debe ser el mismo archivo** (72 sectores, mínimo, recorte, normalización).
  **Listo cuando:** produce un vector de 72 valores en [0, 1].

- [ ] **E10. Visualizar el LiDAR en tiempo real**
  Gráfica polar con matplotlib o enviar a tu laptop.
  **Listo cuando:** ves el contorno de la habitación en vivo.

- [ ] **E11. Grabar datos de referencia (`record_lidar.py`)**
  Captura varios pasillos, esquinas y T.
  **Listo cuando:** tienes ≥ 20 archivos de capturas reales (**hito Semana 4**).

---

## BLOQUE F — Software de navegación (Semana 5)

- [ ] **F1. Crear `main.py` con bucle de periodo fijo**
  Periodo ~100–200 ms sincronizado con una vuelta de LiDAR.
  **Listo cuando:** el bucle corre estable y mide su jitter.

- [ ] **F2. Implementar la máquina de estados**
  `INIT → SELF_TEST → IDLE → RUN_POLICY ⇄ RESCUE → STOP/ERROR`.
  **Listo cuando:** puedes cambiar de estado por comando y cada estado imprime su nombre.

- [ ] **F3. Implementar `SELF_TEST`**
  Verifica LiDAR, encoders, IMU y voltaje de batería.
  **Listo cuando:** si desconectas algo, el robot lo detecta y no arranca.

- [ ] **F4. Implementar `safety.py`**
  Parada si distancia mínima < umbral, LiDAR sin datos, batería baja o comando de parada.
  **Listo cuando:** acercas la mano al robot y se detiene.

- [ ] **F5. Implementar el seguidor de pared real (`wall_follower.py`)**
  **Listo cuando:** recorre un pasillo de 3 m sin tocar paredes.

- [ ] **F6. Probar el seguidor de pared en 10 intentos**
  **Listo cuando:** ≥ 9/10 sin choque.

- [ ] **F7. Implementar el registro de telemetría**
  Guarda LiDAR, odometría, acciones, latencias y estado en CSV.
  **Listo cuando:** al terminar un recorrido tienes un archivo para analizar.

- [ ] **F8. Implementar `policy_runner.py` (ONNX)**
  Con normalización y escalado de acciones.
  **Listo cuando:** corre sobre las capturas grabadas (E11) sin errores.

- [ ] **F9. Modo "dry-run"**
  La política calcula pero no manda a los motores; solo registra.
  **Listo cuando:** ves en el log lo que haría en un recorrido que haces con la mano.

- [ ] **F10. Medir latencia total**
  Desde la lectura del LiDAR hasta el comando al motor.
  **Listo cuando:** latencia media < 150 ms, jitter < 30 ms (y anotada en `robot.yaml` para el sim).

---

## BLOQUE G — Integración con el modelo (Semana 6)

- [ ] **G1. Prueba con ruedas elevadas**
  Pon el robot sobre un soporte y mueve objetos frente al LiDAR.
  **Listo cuando:** el signo y la magnitud de las ruedas son correctos (obstáculo a la izquierda → gira a la derecha).

- [ ] **G2. Activar el botón de parada**
  **Listo cuando:** se detiene de inmediato (< 0.3 s) en 5 de 5 pruebas.

- [ ] **G3. Pasillo recto con política**
  **Listo cuando:** ≥ 9/10 sin choque.

- [ ] **G4. Una curva**
  **Listo cuando:** ≥ 8/10 aciertos.

- [ ] **G5. Una T o bifurcación**
  **Listo cuando:** ≥ 7/10 aciertos.

- [ ] **G6. Laberinto de 2–3 curvas**
  **Listo cuando:** llega a la meta ≥ 5/10 (**hito Semana 6**).

- [ ] **G7. Comparar real vs. simulación**
  Reproduce una misma situación en sim y en real y compara las acciones.
  **Listo cuando:** identificas diferencias (retardo, ruido, velocidades).

- [ ] **G8. Pasar los hallazgos al equipo del modelo**
  Actualizar `robot.yaml` y repetir el entrenamiento/ajuste si es necesario.
  **Listo cuando:** hay un nuevo modelo con parámetros más realistas.

---

## BLOQUE H — Laberinto físico y validación (Semana 7)

- [ ] **H1. Diseñar 3–4 configuraciones de laberinto**
  Dibuja en papel; varía curvas, T y callejones.
  **Listo cuando:** los planos están hechos con medidas.

- [ ] **H2. Conseguir materiales para las paredes**
  Cartón pluma, MDF o PVC, más alto que el plano del LiDAR; color/material que ya probaste (E8).
  **Listo cuando:** tienes paneles suficientes.

- [ ] **H3. Construir el laberinto**
  Fijar paneles (cinta, escuadras) para que no se muevan.
  **Listo cuando:** el laberinto es rígido y tiene el ancho de pasillo planeado.

- [ ] **H4. Marcar inicio y meta**
  **Listo cuando:** el robot "sabe" cuándo llegó (distancia a meta por odometría o marca).

- [ ] **H5. Hacer 10 intentos por configuración**
  Registra: éxito, colisiones, tiempo, observaciones.
  **Listo cuando:** tienes la tabla de resultados.

- [ ] **H6. Analizar fallos con la telemetría**
  **Listo cuando:** sabes si el fallo viene de sensor, odometría, política o mecánica.

- [ ] **H7. Corregir lo que dependa del hardware**
  (Recalibración, apriete mecánico, ajustes de PID.)
  **Listo cuando:** el problema no se repite.

- [ ] **H8. Repetir pruebas hasta cumplir la meta**
  **Listo cuando:** ≥ 60 % de éxito en 10 intentos (**hito Semana 7**).

---

## BLOQUE I — Cierre (Semana 8)

- [ ] **I1. Documentar el diseño**: fotos, esquema de conexiones, BOM final, planos.
- [ ] **I2. Escribir el manual de operación y seguridad** (encendido, carga, parada, qué hacer ante fallas).
- [ ] **I3. Grabar el video demo** (varios intentos, mostrar visualización del LiDAR).
- [ ] **I4. Respaldar todo**: firmware, código de la Pi, modelo ONNX, estadísticas de normalización, `robot.yaml`, logs.
- [ ] **I5. Usar el colchón** para repetir pruebas fallidas.

---

## Resumen de hitos

| Semana | Hito verificable |
|---|---|
| 1 | BOM, `robot.yaml` v1, piezas pedidas (A) |
| 2 | Chasis armado, electrónica de potencia estable (B, C) |
| 3 | Control y odometría calibrados (D13) |
| 4 | LiDAR leyendo y 20 capturas reales (E11) |
| 5 | Seguidor de pared real + policy en dry-run (F) |
| 6 | Política en 2–3 curvas (G6) |
| 7 | Laberinto real ≥ 60 % (H8) |
| 8 | Documentación y demo (I) |

---

## Lista de verificación de seguridad (repasar antes de cada sesión de pruebas)

- [ ] Batería cargada y sin hinchazón ni daños.
- [ ] Botón de parada accesible.
- [ ] Cables lejos del plano del LiDAR y de las ruedas.
- [ ] Primera prueba siempre con ruedas elevadas.
- [ ] Zona despejada de personas y objetos frágiles.

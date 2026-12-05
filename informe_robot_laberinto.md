# Informe de diseño del robot móvil autónomo para laberintos

**Estado:** diseño conceptual preliminar  
**Fecha:** 5 de noviembre de 2026

## 1. Objetivo

Diseñar un robot móvil autónomo capaz de recorrer un laberinto. La arquitectura prevista combina una computadora de placa única para tareas de alto nivel, un microcontrolador para controlar los motores y un sensor LiDAR para percibir el entorno.

Las medidas y componentes que todavía no se han comprobado físicamente se identifican como provisionales.

## 2. Arquitectura general

Se propone un robot compacto con:

- Chasis rectangular con esquinas redondeadas.
- Dos plataformas estructurales.
- Cuatro ruedas, dos a cada lado.
- Dos motores, uno por cada lado.
- Tracción diferencial tipo *skid steering*.
- Transmisión mediante engranajes rectos.
- LiDAR instalado en un soporte elevado y centrado.
- Fabricación mediante impresión 3D.

## 3. Chasis y estructura

| Parámetro | Valor actual | Estado |
|---|---:|---|
| Forma | Rectangular con esquinas redondeadas | Definido |
| Largo | 150 mm | Provisional |
| Ancho | 120 mm | Provisional |
| Material | PETG | Propuesto |
| Fabricación | Impresión 3D | Definido |
| Plataformas | 2 | Definido |
| Espesor de plataforma | 3 mm | Propuesto |
| Separación entre plataformas | 30–35 mm | Propuesta |
| Despeje inferior | 8–10 mm | Propuesta |

Las dimensiones de 150 × 120 mm corresponden únicamente al chasis, no al tamaño exterior total del robot.

### Plataforma inferior

Se prevé instalar:
- Motores y transmisión.
- Ejes y ruedas.
- Batería.
- ESP32.
- Driver de motores.
- Reguladores de voltaje.

### Plataforma superior

Se prevé instalar:
- Raspberry Pi 4.
- Elementos auxiliares que se definan posteriormente.

El LiDAR no ocupa una tercera plataforma completa. Se instalará sobre la plataforma superior mediante un soporte elevado.

## 4. Sistema de locomoción

Se ha elegido una configuración diferencial de cuatro ruedas:

- Dos ruedas en el lado izquierdo.
- Dos ruedas en el lado derecho.
- Un motor controla las dos ruedas izquierdas.
- El otro motor controla las dos ruedas derechas.
- No se contempla utilizar una rueda loca o *caster*.

El robot avanzará, retrocederá y girará variando la velocidad y el sentido de giro de cada lado. Al girar, las ruedas pueden experimentar deslizamiento lateral; esto puede aumentar la resistencia, el desgaste y el consumo.

### Ruedas

| Parámetro | Valor | Estado |
|---|---:|---|
| Cantidad | 4 | Definido |
| Diámetro | 35 mm | Provisional |
| Ancho | 10 mm | Provisional |
| Material de contacto | Goma | Propuesto |
| Integración | Parcialmente integradas en los laterales | Definido conceptualmente |
| Saliente lateral | Aproximadamente 5 mm por lado | Provisional |

El saliente lateral indica cuánto sobresaldría la rueda respecto al borde del chasis. La geometría exacta debe definirse en CAD para comprobar el ancho exterior y evitar interferencias.

## 5. Transmisión mecánica

Se busca mantener una transmisión sencilla, siguiendo el principio de la imagen de referencia compartida.

### Principio de funcionamiento

En cada lado del robot:

1. Un motor acciona un piñón pequeño montado directamente en su eje.
2. El piñón engrana simultáneamente con dos engranajes grandes.
3. Cada engranaje grande está montado directamente en el eje de una rueda.
4. Los dos engranajes grandes giran en el mismo sentido entre sí; por tanto, las dos ruedas de ese lado giran en el mismo sentido.

El sistema se repite de forma simétrica en el lado opuesto. En total se contemplan dos piñones de motor y cuatro engranajes de rueda.

### Dimensiones iniciales para estudiar

| Elemento | Valor propuesto |
|---|---:|
| Tipo | Engranajes rectos |
| Módulo | 0,5 |
| Ángulo de presión | 20° |
| Piñón del motor | 20 dientes |
| Diámetro primitivo del piñón | 10 mm |
| Engranaje de rueda | 60 dientes |
| Diámetro primitivo del engranaje de rueda | 30 mm |
| Relación de transmisión | 3:1 |
| Distancia entre centros de cada engrane | 20 mm |

Con el piñón situado entre los dos engranajes de rueda y estos colocados en lados opuestos, la distancia entre los centros de las ruedas sería aproximadamente 40 mm. Con ruedas de 35 mm de diámetro quedaría una separación nominal de unos 5 mm entre ellas.

**Estas medidas son una propuesta geométrica inicial, no un diseño validado.** Deben comprobarse el espacio real del motor, el ancho de los engranajes, los soportes de los ejes, las holguras y la posibilidad de montar las piezas. También hay que verificar que los engranajes no choquen con las ruedas, el chasis o los elementos de fijación.

## 6. Sensor LiDAR

El sensor disponible es un **SLAMTEC RPLIDAR A1M8**, un LiDAR 2D de
triangulación láser. Sus características confirmadas son:

| Parámetro | Valor |
|---|---:|
| Modelo | SLAMTEC RPLIDAR A1M8 |
| Dimensiones (L × W × H) | 96,8 × 70,3 × 55,0 mm |
| Peso | 170 g |
| Rango | 0,15 m a 12,0 m (A1M8-R5; 6 m en R4 y anteriores) |
| Exactitud | 1 % de la distancia en todo el rango |
| Frecuencia de barrido | 5,5 Hz típica (configurable 1–10 Hz) |
| Frecuencia de muestreo | 8000 muestras/s |
| Puntos por vuelta | ~1450 (0,25° nativo) |
| Interfaz | UART 3,3 V TTL a 115200 bps; alimentación 5 V, ~500 mA |
| Ubicación | Centro, sobre soporte elevado de 15 mm |
| Plano de escaneo | 0,102 m sobre el suelo |
| Visibilidad | 360° |

El plano de escaneo se obtiene de: despeje 9 mm + chasis 50 mm + soporte
15 mm + ventana del A1M8 28 mm = 102 mm. El soporte debe dejar libre el campo
de visión de 360° y mantener el sensor centrado. El A1M8 gira en sentido
horario; el driver debe publicar los escaneos en la convención ROS (0° al
frente, sentido antihorario) para que coincidan con la simulación.

## 7. Computación y electrónica previstas

| Componente | Función | Ubicación prevista | Estado |
|---|---|---|---|
| Raspberry Pi 4 | Procesamiento de alto nivel y navegación | Plataforma superior | Propuesta |
| ESP32 | Control de motores y lectura de encoders | Plataforma inferior | Propuesta |
| Driver de motores | Alimentar y controlar los motores | Plataforma inferior | Pendiente |
| Batería | Alimentación del robot | Plataforma inferior | Pendiente |
| Reguladores | Adaptar tensiones | Plataforma inferior | Pendiente |
| LiDAR | Medición del entorno | Soporte elevado | RPLIDAR A1M8 confirmado, 5,5 Hz |

La división de responsabilidades entre Raspberry Pi y ESP32 es una arquitectura prevista, no una selección final de modelos, conexiones o tensiones.

## 8. Materiales y fabricación

| Pieza | Material o método propuesto |
|---|---|
| Chasis y plataformas | PETG impreso en 3D |
| Soportes | PETG impreso en 3D |
| Engranajes | POM o nylon preferiblemente |
| Engranajes de prueba | Impresión 3D |
| Ejes | Acero |
| Soportes de ejes | Rodamientos o bujes adecuados |
| Superficie de las ruedas | Goma |

Los engranajes impresos pueden servir para validar la geometría, pero su precisión, desgaste y resistencia deben evaluarse antes de utilizarlos en el robot definitivo.

## 9. Objetivo de peso

El rango objetivo planteado es de **700 g a 1 kg**.

Todavía no existe un presupuesto de peso verificado. Se deberá calcular la masa real de cada componente, incluyendo soportes, tornillería, cableado y fijaciones. El LiDAR representa aproximadamente 170 g del total previsto.

## 10. Decisiones y aspectos pendientes

### Decisiones y criterios acordados

- Chasis rectangular con esquinas redondeadas.
- Dimensiones iniciales del chasis: 150 × 120 mm.
- Fabricación mediante impresión 3D.
- Dos plataformas.
- Cuatro ruedas y dos motores.
- Tracción diferencial tipo *skid steering*.
- Dos ruedas por lado, controladas por un motor por lado.
- Ruedas parcialmente integradas en los laterales.
- Transmisión con engranajes rectos, sin correas ni cadenas.
- Un piñón de motor que engrana con dos engranajes grandes por lado.
- Engranajes grandes montados directamente en los ejes de las ruedas.
- Raspberry Pi 4 en la plataforma superior y ESP32 en la inferior, como arquitectura propuesta.
- LiDAR SLAMTEC RPLIDAR A1M8 centrado en un soporte elevado de 15 mm, con el plano de escaneo a 0,102 m.
- Bucle de control a 5,5 Hz, sincronizado con el barrido del A1M8.

### Pendiente de confirmar o calcular

1. Validar en CAD la altura final del soporte del LiDAR y el paso de cables (modelo y especificaciones ya confirmados).
2. Modelo y dimensiones de los motores.
3. Torque y velocidad necesarios para la masa real del robot.
4. Batería, capacidad, tensión y dimensiones.
5. Driver y reguladores compatibles.
6. Geometría definitiva de los engranajes y sus holguras.
7. Posición exacta de los motores y ejes en el chasis.
8. Ancho y largo exteriores del robot, incluyendo ruedas.
9. Validar en CAD la altura final de las plataformas y del soporte del LiDAR.
10. Centro de gravedad, estabilidad y despeje del suelo.
11. Validación de la transmisión mediante CAD o prototipo.
12. Presupuesto de peso y lista de materiales definitiva.

## 11. Próxima etapa recomendada

Antes de imprimir el chasis completo o comprar motores, conviene modelar en CAD **un conjunto de transmisión de un solo lado**. Debe incluir el motor, el piñón, los dos engranajes grandes, los ejes, los soportes y las dos ruedas.

Una vez comprobado que las piezas engranan y no interfieren entre sí, se replica el conjunto para el lado contrario y se ajusta el chasis. Después se incorporan las plataformas, la batería, la electrónica y el soporte del LiDAR.

## 12. Conclusión

El proyecto cuenta con una arquitectura conceptual definida: un robot compacto de dos plataformas, cuatro ruedas, dos motores y transmisión por engranajes rectos, con un LiDAR elevado para percibir el laberinto.

Las dimensiones del chasis, las ruedas y los engranajes constituyen una base inicial. Sin embargo, todavía no se dispone de un modelo CAD validado ni se han seleccionado todos los componentes electrónicos y mecánicos. La siguiente prioridad es verificar la transmisión y el espacio de montaje antes de fabricar el chasis definitivo.

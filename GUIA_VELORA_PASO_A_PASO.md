# VELORA, del primer pasillo al laberinto 10×10

VELORA es un robot que practica cómo llegar a una meta dentro de un laberinto virtual. Mide qué tiene alrededor, calcula cuánto se ha movido y decide si avanzar, girar o volver por donde vino. Todo lo que se cuenta aquí se probó en la computadora. Las pruebas con el robot físico quedan para otra etapa.

VELORA tiene dos maneras de conducir el mismo robot. El **modelo PPO** aprendió a moverse mediante intentos y recompensas. El **navegador con memoria** dibuja su propio mapa de los cruces y pasillos a medida que los descubre. El primero resolvió los tres recorridos sencillos. El segundo permitió enfrentar los laberintos grandes del 5×5, 8×8 y 10×10.

## 1. Cómo pusimos a funcionar el proyecto

La carpeta inicial tenía documentación y resultados de pruebas anteriores. Faltaban archivos del simulador y del entrenamiento. También traía un entorno de Python preparado para Linux. Como el trabajo empezó en Windows, recuperamos una versión relacionada que estaba disponible en el equipo, reconstruimos las partes que faltaban e instalamos las herramientas para ejecutar el proyecto.

**PyBullet** es el simulador. Piensa en él como una pista de pruebas virtual: coloca las paredes, dibuja el robot, mueve su cuerpo y avisa si se produce un choque. **Python** es el lenguaje con el que le damos instrucciones. **Gymnasium** conecta ese mundo con el programa de entrenamiento y organiza tres momentos de cada intento: empezar, dar un paso y saber si terminó.

Las primeras pruebas eran muy concretas. Colocamos el robot frente a una pared para verificar el sensor, lo hicimos avanzar para comprobar la llegada a la meta y lo dirigimos deliberadamente contra una pared para comprobar el aviso de choque. Encontramos que un filtro del simulador hacía que el LiDAR ignorara las paredes. Al corregirlo, las lecturas volvieron a señalar los obstáculos.

## 2. El robot y cómo percibe el laberinto

El diseño pasó de un chasis de **15 × 12 cm** a uno de **14 × 6 cm**. El diseño actual tiene cuatro ruedas de **2,6 cm** de diámetro, **9 cm** entre los ejes delantero y trasero y **1 cm** entre el piso y el chasis. El LiDAR va en el centro. En la simulación, sus rayos salen a unos **5 cm del suelo**. El pequeño saliente lateral del sensor es parte del diseño acordado.

Imagina las ruedas como dos grupos, uno a la izquierda y otro a la derecha. Cuando ambos avanzan de forma pareja, el robot va recto. Si un lado avanza más que el otro, el robot gira. En el simulador verificamos un giro completo de 360° en el sitio. PyBullet representa el espacio que ocupa el robot y sus choques con las paredes. La tracción de cada rueda y el comportamiento de los motores reales quedan por comprobar.

El **LiDAR** mide distancias en todas las direcciones. Es parecido a mirar alrededor con una cinta métrica que gira muy rápido. VELORA simula 720 rayos por vuelta. El modelo PPO resume esa vuelta en 72 zonas y se queda con el obstáculo más cercano de cada zona. Así puede distinguir, por ejemplo, una pared cerca al frente de un pasillo abierto a la izquierda.

La **odometría** es una estimación de cuánto avanzó y giró el robot. Si has caminado tres pasos y girado a la derecha, puedes imaginar dónde estás aunque cierres los ojos. Con el tiempo, los pequeños errores de esa estimación se acumulan. Por eso la simulación añade lecturas imprecisas, algunas medidas perdidas y pequeños retrasos al ejecutar los movimientos.

En cada paso, el robot recibe las distancias del LiDAR y una pista de dónde está la meta. Decide cuánto avanzar y cuánto girar. PyBullet mueve el robot y obtiene nuevas lecturas. El ciclo se repite hasta que llega, choca o agota el límite. **Un paso de simulación es una decisión de movimiento**, como «avanza un poco», mientras que pasar de una casilla a otra puede requerir muchas decisiones.

Las medidas del diseño están en [robot.yaml](robot.yaml). Las reglas de los laberintos, los errores simulados de los sensores y el límite de pasos están en [la configuración del entorno](VELORA-rl/configs/env.yaml).

## 3. Cómo se crean los laberintos y se hacen pruebas justas

Empezamos con un pasillo recto, una curva en L y un laberinto fijo de 3×3. Esos mapas permiten descubrir problemas concretos: el pasillo prueba si el robot puede avanzar, la L obliga a girar y el 3×3 exige completar varios movimientos seguidos.

Para los retos grandes, el programa arma laberintos a partir de una cuadrícula. Abre pasos entre casillas hasta conectarlas y puede quitar paredes adicionales para crear vueltas y caminos alternativos. Eso produce mapas con cruces, callejones y más de una ruta posible. El tamaño indica cuántas casillas hay: un 5×5 tiene 25 y un 10×10 tiene 100.

Cada mapa generado tiene una **semilla**, un número que permite obtenerlo de nuevo. Piensa en ella como el número de una receta. Esto ayudó a comparar dos modelos en los mismos recorridos y a volver al lugar exacto de un fallo. Usamos mapas para **practicar**, otros para **revisar cómo iba el trabajo** y otros para **poner a prueba el resultado**. A esos dos últimos grupos los llamamos *validación* y *test* en los archivos.

En cada prueba contamos llegadas, choques y veces que se agotó el tiempo. Las pruebas grandes aquí usan un máximo de **1.000 pasos simulados** por intento. Si un robot llega en un mapa que mostramos en vivo, tenemos un ejemplo de lo que puede hacer. Si repetimos la prueba en 100 mapas, vemos con qué frecuencia lo logra.

## 4. El primer método: aprender practicando con PPO

PPO es el nombre del método con el que se entrenaron los primeros modelos. Es parecido a aprender un videojuego por intentos. El robot prueba movimientos, recibe puntos cuando se acerca o llega a la meta y pierde puntos cuando choca o agota el tiempo. Tras muchos intentos, el programa cambia el modelo para que sea más probable que elija movimientos que le dieron buenos resultados.

El modelo recibe un resumen de las últimas cuatro vueltas del LiDAR, una pista hacia la meta y la última orden que dio. Con esas pistas aprende qué movimiento hacer a continuación. Su experiencia se guarda en un archivo. En otro archivo se guardan los datos para ajustar los números de entrada de la misma manera que durante el entrenamiento. Esa pareja permite continuar desde lo aprendido.

También probamos dos formas simples de conducir para tener una referencia. Una elige movimientos al azar. La otra trata de seguir una pared y girar al encontrar un obstáculo. Este **seguidor de pared** ayudó a comprobar si entrenar un modelo aportaba una mejora frente a una regla sencilla.

Los tres modelos PPO de los recorridos iniciales alcanzaron **30 de 30 llegadas sin choques en cada nivel**. Cuando cambiamos las dimensiones del chasis, volvimos a poner a prueba esos modelos y obtuvieron el mismo conteo en los tres recorridos. También guardamos los modelos en **ONNX**, otro formato que permite ejecutar lo aprendido. En las pruebas de los recorridos iniciales, los modelos en ambos formatos dieron los mismos resultados por intento. [Resultados de los recorridos iniciales](ESTADO_DEL_PROYECTO.md#resultados-de-referencia-con-la-geometría-anterior)

## 5. Lo que pasó cuando el aprendizaje llegó al 5×5

En mapas que cambiaban, el reto pasó de hacer un buen giro a elegir qué hacer en un cruce y recordar por dónde salir. El primer PPO que comparamos con el chasis nuevo resolvió **4 de 30** mapas de test. El seguidor de pared resolvió **22 de 30** en esos mismos mapas. Revisar las líneas de los recorridos nos permitió localizar choques cerca de esquinas, paredes y callejones. [Comparación del primer 5×5 con el chasis nuevo](VELORA-rl/logs/redesign_140x60/level4_comparison.csv)

Probamos tres ideas para mejorar:

1. **Penalizar más avanzar hacia una pared cercana.** En una comparación de 30 mapas de validación, el modelo inicial hizo 8 llegadas, continuar con las reglas habituales dio 10 y añadir la penalización frontal dio 7. La penalización extra tuvo un resultado peor en esa tanda.
2. **Subir de dificultad poco a poco.** Entrenamos en 3×3 variados, luego en 4×4 y luego otra vez en 5×5. Al comparar los modelos en los mismos 100 mapas de 5×5, el punto de partida resolvió 32. Los modelos guardados después del 3×3, 4×4 y 5×5 resolvieron 38, 40 y 35, respectivamente. El mejor de esa ronda fue el que salió del 4×4. [Comparación de la práctica por tamaños](VELORA-rl/logs/redesign_staged_validation/comparison_5x5.csv)
3. **Practicar dentro de callejones.** En cerca de tres de cada diez intentos de entrenamiento, el robot podía empezar frente al fondo de un callejón. En los mismos 100 mapas de validación pasó de **40 a 42 llegadas** y de **52 a 49 choques totales**. Los choques en callejones subieron de **27 a 32**. Mirar solo las llegadas habría ocultado que el problema concreto seguía presente. [Resultados de la práctica de escape](VELORA-rl/logs/escape_5x5/validation.csv)

El objetivo para el 5×5 era llegar a **80 de 100**. El mejor resultado PPO de esta secuencia fue **42 de 100 en validación**. Ese fue el motivo para añadir otra forma de navegar.

## 6. El segundo método: recordar por dónde pasó

Imagina entrar a un laberinto con un lápiz y una libreta. En el primer cruce dibujas las salidas que ves. Si eliges una que termina en una pared, regresas a tus notas y pruebas otro camino. Esa es la idea del **navegador con memoria**.

Al inicio, el navegador conoce el tamaño general de la cuadrícula y recibe la posición de la meta. Durante el recorrido usa el LiDAR para descubrir si hay un paso abierto y la odometría para calcular en qué casilla está. Las paredes que ve le ayudan a corregir pequeños errores de esa estimación. Guarda las conexiones descubiertas y vuelve por los pasillos que ya conoce si hace falta. **El dibujo de los cruces se crea durante cada recorrido**.

Por ejemplo, si al salir de un callejón puede volver a un cruce anterior, busca una salida que todavía no haya explorado. La dirección de la meta ayuda a elegir por dónde empezar, aunque a veces tenga que alejarse de ella para rodear una pared. Este navegador sigue reglas escritas en el programa y conserva datos de la ruta de ese intento. Los resultados siguientes corresponden a ese navegador.

| Laberinto | Validación | Test | Choques en las pruebas de test |
|---|---:|---:|---:|
| 5×5 | 100 de 100 | 100 de 100 | 0 |
| 8×8 | 89 de 100 | 92 de 100 | 0 |
| 10×10 | — | 17 de 20 | 0 |

En las tandas de test, los 8 intentos restantes del 8×8 y los 3 restantes del 10×10 agotaron los 1.000 pasos. El resultado del 10×10 corresponde a una muestra de 20 mapas, más pequeña que la del 8×8. [Resultados del 5×5 y 8×8](VELORA-rl/logs/grid_nav/comparison.csv) · [Resultados del 10×10](VELORA-rl/logs/showcase_challenge/test_10x10.csv)

## 7. Para qué sirve ROS 2 en esta simulación

Una vez que el robot navegaba, quisimos que el programa que decide el movimiento y el simulador pudieran trabajar por separado. **ROS 2** funciona como un sistema de mensajes entre esos dos programas. El **puente** es el programa que habla con PyBullet. El **controlador** es el que lee las pistas y decide cómo mover el robot. En Windows ejecutamos estos programas en Ubuntu mediante WSL, que permite usar Ubuntu dentro de Windows.

| Canal | Qué viaja por ahí |
|---|---|
| `/scan` | Las distancias que mide el LiDAR. |
| `/odom` | La estimación de dónde está el robot y hacia dónde mira. |
| `/goal_pose` | El lugar al que debe llegar. |
| `/cmd_vel` | La orden de cuánto avanzar y cuánto girar. |
| `/velora/status` | Cómo terminó el intento y cuántos pasos tomó. |

Es un ida y vuelta: el puente envía las lecturas de un momento, el controlador las reúne, decide un movimiento y responde. El puente aplica esa orden en PyBullet. Comprobamos que, cuando falta la orden, el robot se queda quieto. También ajustamos el puente para repetir las lecturas si la respuesta tarda. El PPO guardado resolvió el 3×3 en 64 pasos con ROS 2. El navegador con memoria resolvió un 8×8 en 356 pasos. Ambos recorridos llegaron sin choques. [Lista de canales comprobados](VELORA-rl/logs/ros_velora/topics.txt)

## 8. Qué puedes mostrar en una presentación

La demo abre por defecto dos retos. El **8×8 difícil** tiene una ruta corta posible con 23 giros, frente a 5 giros en la del 8×8 original. El **10×10** tiene 100 casillas y una ruta corta posible con 25 giros. En la prueba gráfica con ROS 2, el navegador llegó a la meta en **681 pasos** en el primer reto y **741** en el segundo, sin chocar.

![Recorrido del robot por el 10×10. El punto verde marca el inicio, la línea azul muestra el camino recorrido y la estrella roja marca la meta.](VELORA-rl/logs/showcase_challenge/reto_10x10_1.png)

Para abrir los retos desde PowerShell en la carpeta `VELORA`:

```powershell
wsl -d Ubuntu -- bash -lc 'cd VELORA-rl && source /opt/ros/jazzy/setup.bash && ~/.local/share/velora/ros-jazzy/bin/python -m ros_velora.showcase --scenario reto'
```

Usa `--scenario ppo` para mostrar el pasillo, la L y el 3×3 con los modelos entrenados. Usa `--scenario all` para mostrar la secuencia completa, desde esos tres recorridos hasta los retos grandes. Al presentar, puedes señalar qué ve el robot al llegar a un cruce y pedir al público que prediga por dónde saldrá. Después, muestra el mapa de su recorrido y compara ese ejemplo con la tabla de resultados.

## 9. Dónde mirar si quieres entender una parte concreta

| Si quieres saber… | Abre… |
|---|---|
| Qué tamaño tiene el robot | [Las medidas del robot](robot.yaml) |
| Cómo se crean los pasillos y las paredes | [El generador de laberintos](VELORA-rl/sim/maze_generator.py) |
| Qué ocurre durante un paso del robot | [El entorno de simulación](VELORA-rl/sim/maze_env.py) |
| Cómo se guardan los modelos entrenados | [El programa de entrenamiento](VELORA-rl/train/train_ppo.py) |
| Cómo se recuerdan los cruces y pasos abiertos | [El navegador con memoria](VELORA-rl/eval/grid_navigation.py) |
| Cómo se mandan los mensajes y se decide la velocidad | [El puente](VELORA-rl/ros_velora/bridge.py) y [el controlador ROS 2](VELORA-rl/ros_velora/controller.py) |
| Cómo se encadenan las pruebas de la presentación | [El programa de la demo](VELORA-rl/ros_velora/showcase.py) |
| Cómo instalar, entrenar o repetir las pruebas | [El estado del proyecto y los comandos](ESTADO_DEL_PROYECTO.md) |

El aprendizaje principal fue mirar **cómo falla** el robot además de contar cuántas veces llega. Los resultados en el 5×5 mostraron el valor de recordar los cruces. Los del 8×8 y el 10×10 mostraron que el tiempo disponible también importa cuando crece el mapa. Gazebo con TurtleBot3 quedó como opción para comprobar el comportamiento en otra simulación. Los resultados de esta guía son de VELORA en PyBullet.

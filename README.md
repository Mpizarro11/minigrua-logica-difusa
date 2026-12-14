# Minigrúa didáctica con lógica difusa

Maqueta de sobremesa para prácticas de Ingeniería Mecatrónica. Reúne fabricación aditiva, instrumentación con un MPU6050 y control de un servomotor en un montaje que permite estudiar cómo influyen la carga, su distancia al mástil y la inclinación en la estabilidad.

## Cómo empezar

Descarga el [kit completo](Minigrua_kit.zip) y descomprímelo para conservar las carpetas del firmware, los modelos y los ensayos. Los archivos individuales también se pueden consultar desde el repositorio.

1. Consulta la [guía de montaje](Guia_de_montaje.html) para la lista de materiales, las conexiones y la calibración. Para abrir sus diagramas y tablas en el navegador, descarga el archivo HTML.
2. Usa los [modelos STL del kit](Minigrua_kit.zip) para fabricar las piezas o ajusta sus dimensiones en el [generador de modelos](generar_stl.py).
3. Abre el [firmware](Minigrua.ino) en Arduino IDE y selecciona Arduino Uno R3 o ESP32 Dev Module clásico. En Uno se usa la librería Servo. En ESP32 se requiere Arduino-ESP32 3.x.
4. Nivela el montaje, selecciona una estación y declara la masa en el monitor serie a 115200 baudios. Usa el [plan de ensayos](plan_ensayos.csv) para registrar las mediciones.

## Práctica de laboratorio

El MPU6050 mide la inclinación del montaje y el operador ingresa la masa en gramos. El firmware compara la salida de un umbral fijo de masa con una puntuación difusa que incorpora la inclinación y la distancia de la carga. Registra ambas salidas por puerto serie. El bloqueo experimental de subida utiliza la lógica difusa y los límites configurados.

El kit incluye 90 ensayos planificados y una herramienta en Python para comparar las alertas con un criterio experimental basado en la reacción del apoyo trasero. La plantilla se entrega sin resultados medidos. Para analizar un CSV completado, ejecuta `python Ensayos/analizar.py ruta/al/registro.csv`.

El montaje está pensado para ensayos didácticos de sobremesa con cargas pequeñas. Los umbrales son parámetros experimentales y el kit carece de una capacidad de carga certificada.

## English overview

This educational desktop crane combines 3D-printed parts, an MPU6050 accelerometer and Arduino Uno or ESP32 firmware. It lets mechatronics students compare a fixed mass threshold with a fuzzy-logic model using tilt and load position. The kit includes printable parts, a Spanish assembly guide, serial telemetry, a trial plan and a Python analysis script. Measurements and performance results have yet to be added to the trial template.

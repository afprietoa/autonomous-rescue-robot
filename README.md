# Simulador del robot seguidor de línea

Este simulador ejecuta el **mismo código del robot** (`MezclaCodigos_v2.ino`) en un computador, sin Arduino. Se usó para obtener los resultados de la sección III del artículo.

## Cómo funciona

`sim.cpp` incluye el sketch del robot con `#include` y lo compila con g++. Las funciones de Arduino y de las librerías `AFMotor` y `EEPROM` están reemplazadas por versiones simuladas (`arduino_stub.h`):

- **Reloj virtual.** Cada llamada a la API (`delay`, `millis`, `pulseIn`, lecturas) avanza el tiempo, así que una corrida de 60 s simulados tarda milisegundos.
- **Cinemática diferencial.** La velocidad de cada rueda es 0,16 cm/s por unidad de PWM, con zona muerta bajo PWM 40, retardo de motor de 30 ms al arrancar y 50 ms al frenar, y ancho de vía de 10 cm.
- **Sensores de línea.** Están 7 cm delante del eje, a la separación `s` indicada. Leen negro si la mancha (radio r = 0,25 cm) toca la cinta. El umbral tiene ruido gaussiano de 0,08 cm.
- **Ultrasónico.** Está 8 cm delante del eje, con cono de unos ±10°.
- **Laberinto.** Cada semilla genera una meta aleatoria (distinta del inicio) y obstáculos cuadrados de 6 cm sobre aristas aleatorias, entre el 45 % y el 55 % de la arista. Se garantiza que la meta sea alcanzable.

**Supuestos.** Los parámetros físicos son supuestos, no mediciones del robot real. Los resultados no sustituyen la validación experimental.

## Archivos

| Archivo | Función |
| --- | --- |
| `sim.cpp` | Programa principal: genera el laberinto, ejecuta `setup()` y `loop()` y clasifica el resultado |
| `arduino_stub.h` | Arduino, `AFMotor` y `EEPROM` simulados, cinemática y sensores |
| `AFMotor.h`, `EEPROM.h` | Redirigen a `arduino_stub.h` |
| `MezclaCodigos_v2.ino` | Código del robot (el mismo que se carga en el Arduino) |

## Requisitos

Un compilador `g++` con soporte de C++17 (Linux, macOS o WSL en Windows). No se usan otras librerías.

## Repetir las 40 corridas del artículo

Desde la carpeta que contiene los cuatro archivos de arriba:

```bash
# 1) Compilar
g++ -O2 -std=c++17 -DSKETCH_PATH='"MezclaCodigos_v2.ino"' -I. sim.cpp -o sim_final

# 2) Ejecutar las semillas 1 a 40 (separación 3,0 cm, celdas de 20 cm, 2 obstáculos)
for s in $(seq 1 40); do ./sim_final $s 3.0 20 2; done > resultados_40.txt

# 3) Contar resultados
awk '{c[$6]++} END{for(k in c) print k, c[k]}' resultados_40.txt
```

La corrida completa tarda unos 3 segundos. El resultado esperado es `OK 40`: las 40 corridas terminan a menos de 6 cm de la meta.

Para calcular el tiempo medio y los desplazamientos por fase (Resultados, texto bajo la Tabla III):

```bash
awk '{ gsub("s","",$8); t+=$8; n++ } END{printf "tiempo medio: %.0f s\n", t/n}' resultados_40.txt
```

Con las semillas 1 a 40 da `64 s`. Los demás datos de ese párrafo se leen de las columnas `opt=`, `ph1=`, `ph2=` y `ph3=`.

## Formato de la salida

Cada línea es una corrida:

```
seed=1 sp=3.0 C=20 obst=2 goal=(0,2) OK  t= 82s opt=4 ph1=6 ph2=4 ph3=6 blq=0/1/1 mism=0 falseblk=0 giroFail=0 perd=0 metaOk=1 metaBad=0
```

| Campo | Significado |
| --- | --- |
| `seed` | Semilla del laberinto y del ruido |
| `sp`, `C`, `obst` | Separación entre sensores (cm), largo de celda (cm) y número de obstáculos |
| `goal` | Nodo meta (x, y) |
| `OK` | Resultado: `OK`, `FALLO`, `TIMEOUT`, `NO_ARRANCO` o `FIN_FUERA` (terminó a más de 6 cm de la meta) |
| `t` | Tiempo simulado total |
| `opt` | Aristas de la ruta óptima real, calculada con BFS sobre el mapa verdadero |
| `ph1`, `ph2`, `ph3` | Llegadas a nodos en las fases de exploración, regreso y ruta óptima |
| `blq` | Aristas bloqueadas detectadas en cada fase (1/2/3) |
| `mism` | Veces que el nodo que cree el robot no coincide con su posición real |
| `falseblk` | Bloqueos detectados donde no había obstáculo |
| `giroFail`, `perd` | Giros fallidos y pérdidas de la línea |
| `metaOk`, `metaBad` | Meta identificada correctamente o en un nodo equivocado |

## Reproducir las otras tablas

Los parámetros del mundo se cambian con variables de entorno. Los argumentos son `semilla separación celda obstáculos`. `TAPE` es el ancho de cinta en cm.

| Experimento del artículo | Comando (con `for s in $(seq 1 40); do ... done`) |
| --- | --- |
| Fig. 4, separación `s` y cinta `w` | `TAPE=1.6 ./sim_final $s 2.0 20 2` (cambia el segundo argumento y `TAPE`) |
| Tabla II, ruido de lectura | `NOISE=0.12 ./sim_final $s 3.0 20 2` |
| Tabla II, velocidad real | `GAIN=0.12 ./sim_final $s 3.0 20 2` (el valor nominal es 0,16) |
| Tabla III, ajustes de parámetros | Editar la constante en una copia de `MezclaCodigos_v2.ino`, recompilar y repetir las 40 corridas |

Ejemplo, separación de 2,0 cm con cinta de 1,2 cm (en el artículo: 36 de 40 correctas):

```bash
for s in $(seq 1 40); do TAPE=1.2 ./sim_final $s 2.0 20 2; done | awk '{c[$6]++} END{for(k in c) print k, c[k]}'
```

## Modo detallado

Un quinto argumento distinto de cero imprime cada evento (llegadas, giros, bloqueos) con la posición real del robot:

```bash
./sim_final 1 3.0 20 2 1
```

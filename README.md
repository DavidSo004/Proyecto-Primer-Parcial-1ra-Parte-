# 🏎️ Proyecto Primer Parcial — Follow the Gap F1Tenth

## Descripción

Proyecto desarrollado para la asignatura **VEHÍCULOS NO TRIPULADOS de ESPOL**.

Consiste en la implementación de un controlador reactivo **Follow the Gap**, diseñado para permitir la navegación autónoma de un vehículo F1Tenth en el circuito de **Zandvoort**.

El controlador utiliza información de un sensor LiDAR para identificar espacios libres, calcular la dirección de navegación y regular la velocidad del vehículo.

También incorpora un sistema automático de conteo de vueltas y cronometraje mediante odometría.

## Objetivos

- Completar 10 vueltas consecutivas sin colisiones.
- Obtener el menor tiempo de vuelta posible.
- Implementar navegación autónoma mediante LiDAR.
- Adaptar la velocidad según las características de la pista.
- Registrar automáticamente los tiempos de cada vuelta.

## Tecnologías utilizadas

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Python 3
- NumPy
- Simulador F1Tenth
- Sensor LiDAR
- Modelo de conducción Ackermann

## Funcionamiento del controlador

El controlador implementa un algoritmo reactivo Follow the Gap.

### 1. Procesamiento del LiDAR

Se reciben las mediciones del tópico `/scan`, eliminando valores inválidos y aplicando filtrado para reducir el ruido.

### 2. Inflación de obstáculos

Se amplían virtualmente los bordes de los obstáculos para proporcionar márgenes de seguridad durante la navegación.

### 3. Selección del espacio libre

Se identifican los espacios transitables y se selecciona una dirección de navegación.

### 4. Control de dirección

Se calcula el ángulo de dirección necesario para seguir el objetivo seleccionado.

En corredores despejados, el algoritmo también utiliza información de las paredes para mejorar la estabilidad de la trayectoria.

### 5. Control de velocidad

La velocidad se regula considerando:

- La dirección del vehículo.
- La curvatura estimada.
- La distancia libre disponible.
- Los límites de aceleración lateral.
- La distancia necesaria para el frenado.
- La anticipación de obstáculos y curvas.

### 6. Contador y cronómetro

Mediante el tópico `/ego_racecar/odom`, el controlador detecta cruces de la línea de salida y registra:

- Número de vueltas completadas.
- Tiempo individual por vuelta.
- Mejor tiempo registrado.
- Tiempo total de la prueba.

El sistema está configurado para finalizar después de 10 vueltas.

## Arquitectura del controlador (`gap_node.py`)

El controlador fue desarrollado en Python utilizando ROS 2 Jazzy. Su implementación se basa en una arquitectura reactiva que procesa continuamente los datos del sensor LiDAR para determinar la dirección y velocidad del vehículo.

El nodo principal se denomina `ReactiveFollowGap` y utiliza tres tópicos ROS 2:

- `/scan`: recibe las mediciones del sensor LiDAR.
- `/ego_racecar/odom`: recibe información de posición y orientación del vehículo.
- `/drive`: publica los comandos de velocidad y dirección Ackermann.

El funcionamiento del algoritmo se organiza en las siguientes etapas.

### 1. Inicialización del nodo — `__init__()`

Esta función configura los elementos necesarios para ejecutar el controlador.

Sus principales responsabilidades son:

- Crear los suscriptores de LiDAR y odometría.
- Crear el publicador de comandos Ackermann.
- Establecer los parámetros geométricos del vehículo.
- Definir los límites de velocidad, aceleración y dirección.
- Inicializar las variables utilizadas para el conteo y cronometraje de vueltas.
- Configurar un mecanismo de supervisión para detectar interrupciones en las lecturas del LiDAR.

### 2. Procesamiento del LiDAR — `prepare_scan()`

Esta función acondiciona las mediciones del LiDAR antes de utilizarlas para la navegación.

Realiza las siguientes operaciones:

1. Convierte las lecturas a un arreglo NumPy.
2. Trata los valores inválidos, como `NaN` e infinito.
3. Limita las distancias al horizonte de planificación configurado.
4. Aplica un filtro de mediana de cinco muestras para reducir irregularidades sin descartar obstáculos cercanos.

El resultado es un conjunto de distancias que se utiliza para identificar espacios transitables.

### 3. Inflación de obstáculos — `widen_obstacles()`

Esta función implementa una técnica conocida como *Disparity Extender*.

El algoritmo identifica diferencias significativas entre las distancias medidas por rayos consecutivos del LiDAR.

Cuando encuentra una discontinuidad, extiende virtualmente el obstáculo hacia el espacio libre, considerando un margen de seguridad.

Adicionalmente, aplica una burbuja de exclusión alrededor del obstáculo cercano seleccionado.

**Objetivo:** evitar que el vehículo seleccione trayectorias demasiado próximas a las paredes, especialmente al ingresar a curvas.

### 4. Identificación del espacio libre — `find_gap()`

Una vez procesadas las mediciones, esta función identifica los intervalos consecutivos que representan espacios libres.

El controlador considera:

- La amplitud angular del espacio disponible.
- La orientación del espacio respecto al vehículo.
- La continuidad con el objetivo seleccionado anteriormente.
- La disponibilidad de un corredor frontal despejado.

Cuando existe suficiente espacio delante, se favorece la selección de un corredor frontal. En otras situaciones, se utiliza una puntuación basada en la amplitud del gap y la continuidad de la trayectoria.

### 5. Estimación del centro del corredor — `corridor_center()`

Esta función busca mejorar la estabilidad del vehículo en las rectas.

Para ello, transforma las mediciones polares del LiDAR a coordenadas cartesianas:

$$
x = r\cos(\theta)
$$

$$
y = r\sin(\theta)
$$

Posteriormente, utiliza puntos detectados a ambos lados del vehículo para aproximar las paredes mediante ajustes lineales.

Cuando las paredes presentan una geometría suficientemente regular y aproximadamente paralela, se calcula una referencia central.

Esta estrategia permite que el vehículo utilice una trayectoria más estable en lugar de perseguir constantemente el punto de mayor distancia del LiDAR.

**Objetivo:** reducir el serpenteo y mejorar la estabilidad durante la conducción a velocidades elevadas.

### 6. Selección del objetivo — `select_target()`

Esta función determina la dirección hacia la cual debe desplazarse el vehículo.

El controlador utiliza dos estrategias:

**En rectas despejadas:**

Se intenta calcular un objetivo a partir del centro geométrico estimado del corredor.

**En curvas o espacios irregulares:**

Se selecciona un objetivo dentro del gap disponible, utilizando suavizado respecto a la dirección anterior.

De esta manera, el algoritmo combina estabilidad en rectas con capacidad de reacción ante curvas.

### 7. Cálculo de la dirección — `scan_callback()`

La función principal procesa las lecturas LiDAR y coordina las etapas del algoritmo.

Después de seleccionar el objetivo, calcula el ángulo de dirección mediante una relación geométrica basada en el modelo Ackermann:

$$
\delta = \tan^{-1}\left(\frac{2L\sin(\alpha)}{L_d}\right)
$$

Donde:

- $\delta$: ángulo de dirección.
- $L$: distancia entre ejes del vehículo.
- $\alpha$: ángulo hacia el objetivo.
- $L_d$: distancia de anticipación (*lookahead*).

También se limita la variación de la dirección entre actualizaciones para evitar cambios excesivamente bruscos.

Finalmente, se publican los comandos de conducción mediante el tópico `/drive`.

### 8. Control adaptativo de velocidad — `safe_speed()`

La velocidad no permanece constante durante todo el recorrido.

El controlador calcula una velocidad objetivo utilizando diferentes criterios:

**Curvatura de la trayectoria**

Reduce la velocidad cuando el vehículo necesita realizar giros pronunciados.

**Aceleración lateral**

Considera la relación entre velocidad, curvatura y aceleración lateral:

$$
a_y = v^2\kappa
$$

De esta expresión se obtiene un límite aproximado de velocidad:

$$
v_{\max}=\sqrt{\frac{a_{y,\max}}{|\kappa|}}
$$

**Distancia de frenado**

Considera el espacio disponible antes de los obstáculos:

$$
v_{\max}=\sqrt{2ad}
$$

Donde \(a\) representa la desaceleración disponible y \(d\) la distancia útil de frenado.

**Anticipación de curvas**

Se utilizan mediciones frontales para ajustar la velocidad antes de alcanzar regiones con menor espacio disponible.

Además, se limita la aceleración longitudinal para evitar incrementos demasiado bruscos de velocidad.

El objetivo es mantener velocidades elevadas en rectas y reducirlas oportunamente cuando las características del circuito lo requieran.

### 9. Contador de vueltas — `odom_callback()`

Esta función utiliza la odometría para registrar automáticamente las vueltas completadas.

Al iniciar la ejecución, el sistema establece una línea de meta virtual utilizando la primera posición y orientación recibidas.

Posteriormente, verifica:

- El cruce de la línea virtual en la dirección correcta.
- La separación lateral respecto al punto de salida.
- Una distancia mínima recorrida.
- Un tiempo mínimo desde el comienzo de la vuelta.
- Que el vehículo haya abandonado previamente la región de salida.

Estas condiciones ayudan a evitar conteos incorrectos provocados por movimientos pequeños cerca de la línea de meta.

Al completar una vuelta válida, el controlador registra su tiempo y actualiza las estadísticas.

### 10. Cronómetro y finalización

El sistema registra automáticamente:

- Tiempo individual de cada vuelta.
- Tiempo total acumulado.
- Mejor tiempo registrado.
- Número de vueltas completadas.

La función `format_time()` permite presentar los resultados con el formato `MM:SS.cc`.

Una vez registradas las 10 vueltas, el controlador ordena detener el vehículo y presenta un resumen de resultados en la terminal.

---

## Parámetros principales del controlador

La siguiente tabla presenta algunos de los parámetros utilizados en la versión final V8.

| Parámetro | Valor | Descripción |
|---|---:|---|
| Horizonte LiDAR | 28.0 m | Distancia máxima procesada |
| Campo de visión | ±85° | Región frontal considerada |
| Margen de pared | 0.30 m | Inflación virtual de obstáculos |
| Distancia mínima de gap | 1.35 m | Umbral para identificar espacio libre |
| Distancia entre ejes | 0.33 m | Parámetro geométrico Ackermann |
| Ángulo máximo de dirección | 0.4189 rad | Límite de dirección |
| Velocidad máxima configurada | 11.0 m/s | Velocidad objetivo en rectas |
| Aceleración lateral máxima asumida | 3.6 m/s² | Límite utilizado para regular velocidad |
| Desaceleración asumida | 4.0 m/s² | Parámetro utilizado en el cálculo de frenado |
| Aceleración longitudinal máxima | 3.2 m/s² | Límite de incremento de velocidad |
| Vueltas objetivo | 10 | Número de vueltas de la prueba |

**Nota:** la velocidad máxima configurada no necesariamente corresponde a la velocidad alcanzada durante toda la simulación. La velocidad solicitada se adapta a las condiciones de navegación y a los límites calculados por el controlador.

## Estructura del repositorio

```text
Proyecto-Primer-Parcial-1ra-Parte/
├── controlador/
│   └── gap_node.py
├── config/
│   └── sim.yaml
├── mapas/
│   ├── Zandvoort_map.png
│   └── Zandvoort_map.yaml
├── evidencias/
│   ├── 01_simulacion_zandvoort.png
│   ├── 02_controlador_funcionando.png
│   └── 03_resultados_10_vueltas.png
├── README.md
└── .gitignore
```

## Instalación

Se necesita tener instalado ROS 2 Jazzy, el simulador F1Tenth y sus dependencias.

Este repositorio contiene los archivos desarrollados y configurados para el proyecto. No incluye una instalación completa del simulador.

Para integrarlos en un workspace F1Tenth existente:

1. Copiar `controlador/gap_node.py` a `src/controllers/controllers/`.
2. Copiar `config/sim.yaml` a `src/f1tenth_gym_ros/config/`.
3. Copiar los archivos de `mapas/` a `src/f1tenth_gym_ros/maps/`.
4. Ajustar la ruta `map_path` de `sim.yaml` a la ubicación real del mapa en el equipo.
5. Compilar el workspace.

## Compilación

Desde la raíz del workspace F1Tenth:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select controllers f1tenth_gym_ros
source install/setup.bash
```

## Ejecución

### Terminal 1 — Simulador

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

### Terminal 2 — Controlador

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run controllers gap_node
```

Las dependencias de Python deben estar instaladas en el entorno utilizado para ejecutar ROS 2.

## Tópicos ROS 2

| Tópico | Tipo de mensaje | Función |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Lecturas del LiDAR |
| `/drive` | `ackermann_msgs/AckermannDriveStamped` | Comandos de conducción |
| `/ego_racecar/odom` | `nav_msgs/Odometry` | Odometría y conteo de vueltas |

## Evidencias de implementación

### Simulación del circuito Zandvoort

El controlador fue implementado y probado utilizando el simulador F1Tenth en ROS 2 Jazzy.

![Simulación F1Tenth en Zandvoort](evidencias/01_simulacion_zandvoort.png)

### Controlador reactivo en funcionamiento

La siguiente captura muestra la ejecución del controlador Follow the Gap, incluyendo información de navegación, velocidad y vueltas completadas.

![Controlador Follow the Gap funcionando](evidencias/02_controlador_funcionando.png)

### Resultados de las 10 vueltas

El controlador incorpora un sistema automático de conteo y cronometraje utilizando odometría.

El sistema registra el tiempo individual de cada vuelta, identifica la vuelta más rápida y calcula el tiempo total de ejecución.

![Resultados de las 10 vueltas](evidencias/03_resultados_10_vueltas.png)

## Video de demostración

El siguiente video presenta una demostración del proyecto F1Tenth desarrollado para la asignatura Vehículos No Tripulados.

[![Demostración del controlador F1Tenth](https://img.youtube.com/vi/2QzToQebeSE/hqdefault.jpg)](https://youtu.be/2QzToQebeSE)

**[Ver video de demostración en YouTube](https://youtu.be/2QzToQebeSE)**

---

## Autor

**David Solís Andrade**

Escuela Superior Politécnica del Litoral — ESPOL

Asignatura: VEHÍCULOS NO TRIPULADOS

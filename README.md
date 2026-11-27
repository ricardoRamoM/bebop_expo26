# bebop_expo26

Interfaz gráfica y ejecutor de misiones autónomas para el **Parrot Bebop 2**, hecho con **ROS Noetic** (Ubuntu 20.04).

Se presentó en la **Expo UDLAP 2026**. Su lógica (máquina de estados, percepción, HUD y misiones) viene del sistema desarrollado para el dron **DJI Mini 3 Pro** en la competencia **IMAV 2026**, adaptado para volar con el Bebop 2 a través de `bebop_autonomy`.

## Interfaz

La ventana muestra el video de la cámara del Bebop con un HUD encima: misión y fase actuales, batería, rumbo, altura, posición, yaw, velocidad, FPS y un mensaje de estado. Abajo aparece el menú de teclas según el modo.

**Menú principal (IDLE):** lista las pruebas en tierra y las misiones de vuelo con su tecla.

![Menú principal](docs/images/img_1.png)

![Menú principal con la cámara en el laboratorio](docs/images/img_2.png)

**Pruebas en tierra:** cada prueba muestra el detector activo sobre el video. Aquí, el test de gimbal con la cámara hacia abajo y el test de barras, que informa "Sin detección de barras" cuando no hay ninguna a la vista.

| Test de gimbal | Test de barras |
|---|---|
| ![Test de gimbal](docs/images/img_3.png) | ![Test de barras](docs/images/img_4.png) |

### Teclas generales

| Tecla | Acción |
|-------|--------|
| `esc` | Pasa a control manual |
| `espacio` | Aterrizar de inmediato |
| `h` | Muestra u oculta el HUD |
| `q` | Salir |

En las pruebas en tierra, `wasd`, `r`/`f` y `z` mueven el dron, `t`/`g` mueven el gimbal y `x` sale de la prueba.

## Qué hace

- Abre una ventana con el video de la cámara del Bebop, un HUD con el estado del dron y una consola de comandos.
- Ejecuta misiones definidas como listas de pasos (máquina de estados) que se lanzan con una tecla.
- Detecta con visión clásica (sin redes neuronales): marcadores ArUco, cajas (negra o blanca, según `MODO_CAJA`), ventanas, barras de colores y bebés por firma de color.
- Controla el dron publicando en los topics de `bebop_autonomy` (`/bebop/cmd_vel`, `/bebop/takeoff`, `/bebop/land`).

Para entender cómo fluye la información entre visión, misiones, movimiento e interfaz, consulta [docs/FLUJO.md](docs/FLUJO.md).

## Requisitos

- Ubuntu 20.04 y ROS Noetic
- [`bebop_autonomy`](https://github.com/AutonomyLab/bebop_autonomy) compilado en el mismo workspace (este repo **no** lo incluye)
- `cv_bridge` y `python3-numpy` (los instala `rosdep`)
- OpenCV con el módulo `cv2.aruco` (probado con **OpenCV 4.12.0**; no se ha verificado con otras versiones)
- Parrot Bebop 2 con la laptop conectada a su red WiFi (IP por defecto `192.168.42.1`)

Verifica que OpenCV tenga ArUco:

```bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"
```

Debe imprimir la versión y `True`. Si no tienes OpenCV, instálalo con `pip3 install opencv-python`.

## Instalación

```bash
# 1. Crear el workspace (omite este paso si ya tienes uno)
mkdir -p ~/bebop_ws/src
cd ~/bebop_ws/src

# 2. Clonar el driver y este paquete
git clone https://github.com/AutonomyLab/bebop_autonomy.git
git clone https://github.com/ricardoRamoM/bebop_expo26.git

# 3. Dependencias de ROS
cd ~/bebop_ws
rosdep install --from-paths src --ignore-src -r -y

# 4. Compilar
catkin_make
source devel/setup.bash
```

Para no repetir el `source` en cada terminal:

```bash
echo "source ~/bebop_ws/devel/setup.bash" >> ~/.bashrc
```

## Uso

Enciende el Bebop 2, conecta la laptop a su red WiFi y abre **3 terminales** (con el workspace cargado):

```bash
# Terminal 1
roscore
```

```bash
# Terminal 2: driver del Bebop
roslaunch bebop_driver bebop_node.launch
```

```bash
# Terminal 3: interfaz, visión y misiones
rosrun bebop_expo26 imav_node.py
```

Comprueba que el driver conectó con `rostopic list | grep bebop`. Luego, desde la ventana de la interfaz, elige una misión con su tecla.

### Con un solo launch (experimental)

El paquete incluye `launch/imav.launch`, que levanta el driver y el nodo juntos (espera 5 s entre ambos):

```bash
roslaunch bebop_expo26 imav.launch
```

> Aún no está validado en vuelo. Si falla, usa las 3 terminales de arriba.

### Probar la visión sin el dron

`percepcion.py` funciona por separado con una webcam, una imagen o un video:

```bash
python3 scripts/imav/percepcion.py camara aruco
python3 scripts/imav/percepcion.py video.mp4 cajas
python3 scripts/imav/percepcion.py -h
```

Modos: `cajas`, `aruco`, `ventana`, `barras`, `bebes`, `calibrar`.

## Teclas de misión

Están definidas en `TECLAS_MISION` de `scripts/imav/misiones_3_expo.py`.

| Tecla | Misión | Descripción |
|-------|--------|-------------|
| `e` | `rutina_expo` | Rutina de demostración de la expo: cruza, centra en caja y navega entre ArUcos |
| `3` | `solo_vuelo` | Despega y se queda estacionario |
| `9` | `manual` | Control manual por teclado |
| `0` | `secuencia` | Secuencia personalizada de movimientos |
| `4` | `cajas` | Centra una caja, desciende y retrocede |
| `5` | `aruco_solo` | Busca y centra un ArUco |
| `t` | `avanzar_hacia_aruco` | Avanza hasta detectar el ArUco y se centra |
| `u` | `aruco_alinear` | Centra y alinea el yaw con el ArUco |
| `l` | `aruco_aterrizar` | Aterriza sobre un ArUco |
| `w` | `ventanas` | Centra la ventana azul |
| `r` / `j` / `k` | `barras`, `barras_verde`, `barras_azul` | Pasa sobre o bajo una barra de color |
| `p` | `cuarto_oscuro` | Cuarto oscuro (observación de bebés) |
| `o` | `cuarto_aterrizaje` | Cuarto oscuro con salida y aterrizaje |
| `n` | `cajas_navegadas` | Llega a la zona de cajas guiado por ArUco |
| `m` | `test_altura` | Prueba de altura con ArUco |
| `6` | `cajas_aruco` | Cajas + ArUco de salida y aterrizaje |
| `y` | `cajas_lateral` | Busca la caja moviéndose a la derecha |

Pruebas de visión en tierra (no despegan): `2` gimbal, `7` cajas, `8` ArUco, `v` ventana, `b` barras, `i` bebés.

## Estructura

```
bebop_expo26/
├── docs/images/              # capturas del README
├── launch/
│   ├── bebop_node.launch     # driver del Bebop (bebop_autonomy)
│   └── imav.launch           # driver + nodo (experimental)
├── scripts/
│   ├── imav_node.py          # nodo principal
│   └── imav/
│       ├── bebop_ros.py          # interfaz con el Bebop (topics de ROS)
│       ├── percepcion.py         # punto de entrada de la visión
│       ├── interfaz_3_expo.py    # ventana, HUD y teclado
│       ├── mision_imav_3_expo.py # motor de la FSM y handlers
│       ├── misiones_3_expo.py    # misiones, constantes de vuelo y teclas
│       └── vision/               # detectores: aruco, cajas, ventanas, barras, bebés, colores
├── CMakeLists.txt
└── package.xml
```

## Crear o modificar una misión

Todo está en `scripts/imav/misiones_3_expo.py`, sin tocar la FSM:

1. Define una lista de pasos:

```python
MISION_MIA = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.CAJAS_SOLO),
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_EXPO}),
]
```

2. Agrégala al diccionario `MISIONES`.
3. Asígnale una tecla en `TECLAS_MISION`.

Las velocidades, tiempos y umbrales de cada misión están como constantes al inicio del mismo archivo. Para añadir un detector nuevo, regístralo en `ejecutar_deteccion()` de `percepcion.py`.

## Seguridad

- Prueba en un espacio libre y con el dron a la vista.
- Ten siempre a mano el aterrizaje manual o de emergencia.
- Las constantes de movimiento están calibradas para el Bebop 2 sin parrilla y pueden variar con la batería, el piso y el peso del dron. Ajusta primero en tierra y con velocidades bajas.

## Origen y créditos

Adaptado del sistema autónomo desarrollado para el DJI Mini 3 Pro en IMAV 2026. Usa [`bebop_autonomy`](https://github.com/AutonomyLab/bebop_autonomy) de AutonomyLab como driver.

Autor: Ricardo Ramos Morales ([@ricardoRamoM](https://github.com/ricardoRamoM)).

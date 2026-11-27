# Flujo de información

Cómo viaja la información dentro de `bebop_expo26`: desde que llega una imagen del Bebop 2 hasta que sale un comando de movimiento. Todo corre en **un solo proceso**, `imav_node.py`, que reúne la visión, la máquina de estados (FSM) de misiones y la interfaz.

## 1. Vista general

```mermaid
flowchart LR
    subgraph DRON["Bebop 2"]
        CAM["Cámara"]
        MOT["Motores y cámara virtual"]
    end

    subgraph DRV["bebop_driver (bebop_autonomy)"]
        TIN["Topics de entrada<br/>image_raw, states, odom"]
        TOUT["Topics de salida<br/>cmd_vel, takeoff, land, camera_control"]
    end

    subgraph NODO["imav_node.py"]
        LV["LectorVideo<br/>bebop_ros.py"]
        DR["Dron<br/>bebop_ros.py"]
        LOOP["Bucle principal"]
        FSM["MaquinaEstados<br/>mision_imav_3_expo.py"]
        PER["percepcion.py + vision/"]
        MIS["misiones_3_expo.py<br/>datos de misiones"]
        HUD["HUD<br/>interfaz_3_expo.py"]
        WIN["Ventana OpenCV<br/>imshow y waitKey"]
    end

    USR(["Operador"])

    CAM --> TIN
    TIN -->|"imagen"| LV
    TIN -->|"telemetría y odometría"| DR
    LV -->|"frame"| LOOP
    LOOP -->|"tick con frame"| FSM
    FSM -->|"ejecutar_deteccion"| PER
    PER -->|"imagen anotada y datos"| FSM
    MIS -->|"pasos y constantes"| FSM
    FSM -->|"mover, despegar, aterrizar, gimbal"| DR
    DR --> TOUT --> MOT
    DR -->|"estado del dron"| FSM
    FSM -->|"imagen anotada"| LOOP
    LOOP --> HUD --> WIN
    USR -->|"teclado"| WIN
    WIN -->|"tecla"| LOOP
    LOOP -->|"procesar_tecla"| FSM
```

| Pieza | Archivo | Responsabilidad |
|---|---|---|
| Nodo y bucle principal | `scripts/imav_node.py` | Crea el nodo, lee video, llama a la FSM, muestra la ventana, lee el teclado y vigila la pérdida de video |
| Dron y video | `scripts/imav/bebop_ros.py` | `LectorVideo` recibe la imagen. `Dron` recibe telemetría y publica los comandos |
| Motor de misiones | `scripts/imav/mision_imav_3_expo.py` | Clase `MaquinaEstados`: un *handler* por estado, lazos de centrado, teclado y vigilancia |
| Datos de misiones | `scripts/imav/misiones_3_expo.py` | Solo datos: `Estado`, `Paso`, constantes de vuelo, `MISIONES`, `TECLAS_MISION` y `TECLAS_TEST` |
| Percepción | `scripts/imav/percepcion.py` y `vision/` | Convierte un frame en datos de detección |
| HUD | `scripts/imav/interfaz_3_expo.py` | Dibuja el estado sobre el frame y genera el menú de teclas |

La separación es deliberada: `misiones_3_expo.py` **no** importa al motor, así que afinar una misión no toca la lógica.

## 2. Un ciclo de trabajo

El bucle de `imav_node.py` procesa un frame nuevo cada vez que llega uno:

```mermaid
sequenceDiagram
    participant D as Bebop 2
    participant V as LectorVideo
    participant N as Bucle de imav_node
    participant F as MaquinaEstados
    participant P as percepcion.py
    participant R as Dron
    participant H as HUD y ventana
    participant O as Operador

    D->>V: image_raw
    N->>V: leer
    V-->>N: frame y número de secuencia
    N->>N: reduce el frame a 960 px de ancho
    N->>F: tick con frame reducido y frame completo
    F->>R: actualizar_estimaciones y vigilar
    F->>P: ejecutar_deteccion del detector activo
    P-->>F: imagen anotada y datos
    F->>F: handler del estado calcula los sticks
    F->>R: mover, gimbal, despegar o aterrizar
    R->>D: cmd_vel a 20 Hz
    F-->>N: imagen anotada
    N->>H: dibujar HUD e imshow
    O->>H: tecla
    N->>F: procesar_tecla
```

En palabras:

1. `LectorVideo` guarda el último frame y un número de secuencia. El bucle solo procesa cuando la secuencia cambia.
2. El frame se reduce a `ANCHO_PROCESO` (960 px). Se conserva también el frame completo, que solo usa el ArUco.
3. `fsm.tick(frame, frame_completo)` actualiza estimaciones, vigila batería y condiciones de seguridad, corre la detección del detector activo y llama al *handler* del estado actual. Devuelve la imagen anotada.
4. El HUD dibuja encima y la ventana la muestra.
5. `cv2.waitKey` lee el teclado. `h` oculta el HUD en el propio bucle; el resto va a `fsm.procesar_tecla`.
6. Si el estado llega a `FIN`, el bucle lo regresa a `IDLE`.

### Si falla el video

| Sin imagen nueva durante | Acción |
|---|---|
| Más de 0.5 s (`FRAME_VIEJO_DETENER`) | Detiene el dron (sticks en cero) |
| Más de 4 s (`SIN_VIDEO_ABORTA`) | La FSM aborta y aterriza de emergencia |

## 3. Comunicación con el Bebop (`bebop_ros.py`)

| Dirección | Topic | Uso |
|---|---|---|
| Entrada | `/bebop/image_raw` | Imagen. Se convierte a BGR sin `cv_bridge` |
| Entrada | `/bebop/states/ardrone3/PilotingState/SpeedChanged` | Velocidad |
| Entrada | `/bebop/states/ardrone3/PilotingState/AltitudeChanged` | Altura |
| Entrada | `/bebop/states/ardrone3/PilotingState/AttitudeChanged` | Yaw, de donde sale el rumbo |
| Entrada | `/bebop/states/ardrone3/PilotingState/FlyingStateChanged` | Estado de vuelo |
| Entrada | `/bebop/states/common/CommonState/BatteryStateChanged` | Batería |
| Entrada | `/bebop/odom` | Posición y yaw de odometría (para el HUD) |
| Salida | `/bebop/cmd_vel` | Movimiento (`Twist`, de -1 a 1) |
| Salida | `/bebop/takeoff` y `/bebop/land` | Despegue y aterrizaje |
| Salida | `/bebop/reset` | Corte de motores (definido, no se usa en el aterrizaje de emergencia) |
| Salida | `/bebop/camera_control` | Orientación de la cámara virtual (`Twist` en grados) |

## 4. Visión

`percepcion.py` es el único punto de entrada. `ejecutar_deteccion(detector, frame, frame_completo, aruco, params)` traduce el nombre del detector activo a la llamada concreta y siempre devuelve `(imagen_anotada, datos)`.

El **detector activo** (`fsm.detector`) lo fija cada handler al empezar su fase, o la tecla de prueba en tierra (`TECLAS_TEST`).

| Detector | Módulo | Qué busca | Cámara |
|---|---|---|---|
| `caja` / `cajas` | `vision/cajas.py` | Caja negra o blanca, según `MODO_CAJA` | Abajo |
| `aruco` | `vision/aruco.py` | Marcador ArUco con el ID objetivo | Abajo |
| `ventana` | `vision/ventanas.py` | Ventana por su marco de color (hueco) | Al frente |
| `barras` | `vision/barras.py` | Barras horizontales rojas, azules o verdes | Al frente |
| `bebes` | `vision/bebes.py` | Bebés por firma de color (rojo, azul y gris) | -75° y yaw +20° |

Apoyan: `colores.py` (rangos HSV y máscaras), `clahe.py` (anti-reflejos) y `calibrar.py` (calibración de la focal con un ArUco).

Todos los detectores devuelven claves comunes, por lo que **un solo controlador de centrado sirve para todos**:

| Clave | Significado |
|---|---|
| `detected` | `True` si hay detección |
| `cx`, `cy` | Centro del objetivo en píxeles |
| `center_x`, `center_y` | Centro de la imagen |
| `error_x`, `error_y` | Diferencia entre el objetivo y el centro |

Detalles:

- Los detectores trabajan sobre el frame reducido. **ArUco** trabaja sobre el frame completo y luego se reescalan sus resultados.
- `DetectorAruco` y `DetectorBebes` guardan estado (seguimiento y filtro temporal), por eso los crea y reinicia la FSM.
- `bebes` puede ir en el paso `MOVIMIENTO_CUARTO_OSCURO` con `params={"detectar_bebes": True}`.
- Para añadir un detector, se registra en `ejecutar_deteccion()` y la FSM no cambia.

## 5. Misiones y máquina de estados

### Cómo se define una misión

Todo está en `misiones_3_expo.py`:

```mermaid
flowchart TD
    K["Tecla"] --> TM["TECLAS_MISION"]
    TM -->|"nombre"| MD["MISIONES"]
    MD --> L["Lista de Paso"]
    L --> P1["Paso: estado, timeout, params"]
```

- **`Estado`**: todos los estados (framework, pasos de misión y pruebas).
- **`Paso(estado, timeout, params)`**: una etapa. `params` lleva los valores propios del paso (por ejemplo `aruco_id` o `direccion`).
- **`MISIONES`**: nombre de misión a lista de pasos.
- **`TECLAS_MISION`** y **`TECLAS_TEST`**: tecla a misión, o tecla a prueba de visión.

Combinar misiones es concatenar listas.

### Cómo se ejecuta

1. `iniciar_mision(nombre)` corre `dron.preflight()`: exige telemetría reciente (menos de 2 s) y batería de al menos 15 %. Si falla, la misión no arranca y el HUD muestra el motivo.
2. Copia los pasos y entra a `DESPEGUE`.
3. `_h_despegue` publica `takeoff`, espera `T_DESPEGUE`, marca al dron en vuelo y entra al **primer paso**.
4. En cada ciclo corre el *handler* del estado del paso actual. Cuando termina (o falla), el handler llama a `_avanzar_paso()` y el motor entra al siguiente paso.
5. Al acabar la lista, el motor va a `ATERRIZAJE`: baja lento con `cmd_vel` hasta `ALTURA_ATERRIZAJE_LENTO_M`, publica `land` y espera a que el dron esté quieto. Luego pasa a `FIN`, y el bucle lo regresa a `IDLE`.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> DESPEGUE: tecla de misión y preflight OK
    DESPEGUE --> Paso1: T_DESPEGUE
    Paso1 --> Paso2: handler termina
    Paso2 --> PasoN: handler termina
    PasoN --> ATERRIZAJE: fin de la lista
    ATERRIZAJE --> FIN: quieto tras land
    FIN --> IDLE

    IDLE --> PRUEBA: tecla de prueba
    PRUEBA --> IDLE: x

    Paso1 --> MANUAL: esc
    MANUAL --> ATERRIZAJE: x
    Paso1 --> ATERRIZAJE: espacio
    Paso2 --> ATERRIZAJE: espacio
    PasoN --> ATERRIZAJE: espacio
    Paso1 --> ATERRIZAJE: abortar
```

Reglas de diseño que respeta el motor:

- Un *handler* solo dice "terminé" o "falló". **No** salta a otro estado de misión: el motor decide qué sigue.
- Un fallo dentro de un paso (por ejemplo, perder la caja) se resuelve con subfases internas del handler.
- Nunca se ramifica por el nombre de la misión. Si dos misiones usan el mismo estado con valores distintos, se usa `params` en el `Paso`.
- Cada paso tiene un tiempo máximo (`T_PASO_MAX`).

Estados del *framework*: `IDLE`, `DESPEGUE`, `ATERRIZAJE`, `FIN`, `CONTROL_PILOTO`, `MANUAL`, `SECUENCIA`. Los `TEST_*` solo activan un detector y no despegan.

### Ejemplo: `rutina_expo` (tecla `e`)

```mermaid
flowchart TD
    A["ESPERAR 1 s"] --> B["SECUENCIA: SECUENCIA_CRUZAR"]
    B --> C["ESPERAR 2 s"]
    C --> D["CAJAS_SOLO<br/>centra la caja, desciende, sube"]
    D --> E["ESPERAR 5 s"]
    E --> F["AVANZAR_HACIA_ARUCO<br/>ArUco de la expo, hacia la derecha"]
    F --> G["ESPERAR 3 s"]
    G --> H["ARUCO_CENTRAR<br/>ArUco de la expo"]
    H --> I["ESPERAR 3 s"]
    I --> J["AVANZAR_HACIA_ARUCO<br/>ArUco de aterrizaje, hacia atrás"]
    J --> K["ESPERAR 3 s"]
    K --> L["ARUCO_CENTRAR<br/>ArUco de aterrizaje"]
    L --> M["ESPERAR 1 s"]
    M --> N["ATERRIZAJE"]
```

`ESPERAR` deja al dron en hover entre maniobras (`params={"t": segundos}`).

## 6. Movimiento

### De un paso a un comando

```mermaid
flowchart LR
    H["Handler del estado"] -->|"mover con adelante, derecha, arriba, giro"| M["Dron.mover"]
    M -->|"signos y escala"| S["Dron._set"]
    S -->|"recorte a 0.20"| SP["Setpoint Twist"]
    SP --> T["Timer a 20 Hz"]
    T -->|"cmd_vel"| D["Bebop 2"]
    W["Watchdog 1 s"] -.->|"si el setpoint es viejo, publica cero"| T
```

- Los handlers piensan en el convenio de la FSM: `adelante`, `derecha`, `arriba` y `giro` (positivo = horario).
- `Dron.mover` convierte al convenio de ROS (en ROS, +y es izquierda y +yaw es antihorario) y multiplica por `ESCALA_VELOCIDAD` (0.6). El lateral lleva además `ESCALA_LATERAL` (0.6).
- `_set` recorta cada eje a `STICK_MAX` (0.20) y guarda el setpoint.
- Un temporizador publica el setpoint en `/bebop/cmd_vel` a 20 Hz. Si el handler deja de renovarlo durante 1 s, publica cero: el dron se detiene solo.
- Las constantes `INVERTIR_*` de `bebop_ros.py` corrigen un eje si el dron se mueve al revés.

### Formas de moverse

| Tipo | Cómo funciona | Ejemplos |
|---|---|---|
| **Centrado con visión** | Control proporcional: stick = `KP` × error, con zona muerta (`DEADBAND_PX`), tope de salida y varios frames seguidos dentro de la zona para confirmar | `ARUCO_CENTRAR`, `CAJAS_SOLO`, `VENTANA_SOLO` |
| **Avance continuo** | Stick constante hasta confirmar la detección del objetivo durante varios frames | `AVANZAR_HACIA_ARUCO` |
| **Impulsos** | Movimiento corto y pausa para detectar, repetido según un plan de bloques `("adelante", n)` | `IR_A_CAJAS`, `CAJAS_BARRIDO` |
| **Secuencia fija** | Lista de `(duración, {eje: valor})`, también admite pasos con `yaw` o `dist` | `SECUENCIA_CRUZAR` |
| **Manual** | Pulsos de `T_PULSO_MANUAL` por cada tecla | `esc` y pruebas |

El centrado cambia según la cámara:

| Función | Cámara | Qué corrige |
|---|---|---|
| `centrado` | Abajo | `error_y` es avance: devuelve (adelante, derecha) |
| `centrado_frente` | Al frente | `error_y` es altura: devuelve (derecha, arriba) |
| `centrado_barras` | Al frente | La altura sale de `ajuste_px` de la barra |
| `centrado_barr` | Abajo | Igual que `centrado`, con constantes más suaves para el barrido |

### Giro, altura y cámara

- **Giro:** lazo cerrado sobre el rumbo (`heading`, que sale del yaw de `AttitudeChanged`). `iniciar_giro(grados)` fija el objetivo y `paso_giro()` corrige con `KP_GIRO` hasta `TOL_GIRO`. El Bebop mide el yaw relativo al arranque, no con brújula magnética.
- **Altura:** viene directa de `AltitudeChanged`. Los pasos de subida y descenso se detienen al llegar a la altura objetivo o al agotar su tiempo máximo.
- **Cámara:** el Bebop no tiene gimbal físico. `/bebop/camera_control` mueve una cámara virtual (recorte de ojo de pez): *pitch* de -83° a +17° y *yaw* digital de ±35°. "Abajo" son -83° y "al frente" 0°.

## 7. Seguridad

| Evento | Respuesta |
|---|---|
| `espacio` | Aterrizaje de emergencia inmediato, desde cualquier estado |
| `esc` | Cancela la misión y pasa a `MANUAL` (excepto durante `ATERRIZAJE`, o en `IDLE` y `FIN` con el dron en tierra) |
| Batería menor a 10 % (`BATERIA_CRITICA`) en vuelo | La FSM aborta y aterriza |
| Sin video más de 0.5 s | El dron se detiene |
| Sin video más de 4 s | La FSM aborta y aterriza |
| `Ctrl+C` o señal de salida | Aterrizaje de emergencia antes de cerrar |
| Se acaba el tiempo de un paso | El paso termina y la misión continúa |

El **aterrizaje de emergencia** baja despacio con `cmd_vel` hasta una altura mínima, publica `land` tres veces y marca al dron como aterrizado. Es bloqueante. Se usa `land` y no `reset`, porque `reset` corta los motores en el aire.

## 8. Interfaz y teclado

La ventana es de OpenCV. `imav_node.py` la crea, muestra cada frame y lee el teclado; `interfaz_3_expo.py` solo aporta el HUD y las constantes de video.

El **HUD** dibuja sobre el frame:

- misión y fase actuales,
- batería, rumbo, altura estimada, posición y yaw de odometría, velocidad y FPS,
- estado de vuelo y un mensaje de la FSM (`Msg:`),
- un menú de teclas que cambia según el estado. Se genera solo a partir de `TECLAS_MISION` y `TECLAS_TEST`, así que una tecla nueva aparece sin tocar la interfaz.

| Estado | Teclas que acepta |
|---|---|
| `IDLE` | Teclas de `TECLAS_MISION` y de `TECLAS_TEST`, `q` para salir |
| Pruebas en tierra | `x` sale, `wasd` `r`/`f` `z`/`c` mueven, `t`/`g` mueven la cámara, otra tecla de prueba cambia de detector |
| `MANUAL` | `wasd` `r`/`f` `z`/`c`, `t`/`g`, `x` aterriza, teclas de prueba |
| Cualquiera | `espacio` aterriza, `esc` pasa a manual, `h` oculta el HUD |

`q` solo cierra el programa si el dron está en tierra.

## 9. Código heredado del DJI

El sistema nació para el DJI Mini 3 Pro y conserva piezas que `imav_node.py` ya no usa:

- `interfaz_3_expo.py`: `conectar()`, `elegir_fuente()`, `LectorVideo` y la captura por GStreamer son de WildBridge. Hoy `imav_node.py` usa los equivalentes de `bebop_ros.py`. De ese archivo solo se necesitan `HUD` y las constantes de video.
- `mision_imav_3_expo.py`: su función `main()` es la versión antigua del nodo.
- `vision/calibrar.py` y `vision/diag_dron.py`: son herramientas independientes pensadas para el stream del DJI (MediaMTX); no se conectan al Bebop sin adaptarlas.

Se pueden limpiar sin afectar el vuelo, pero conviene probar después.

## 10. Dónde tocar según lo que quieras cambiar

| Quiero... | Edito |
|---|---|
| Crear o reordenar una misión | `misiones_3_expo.py`: lista de `Paso`, `MISIONES` y `TECLAS_MISION` |
| Ajustar velocidades, tiempos o umbrales | Constantes al inicio de `misiones_3_expo.py` |
| Cambiar el comportamiento de un estado | Su `_h_*` en `mision_imav_3_expo.py` |
| Añadir un tipo de fase nuevo | Un `Estado` en `misiones_3_expo.py`, un `_h_*` y registrarlo en `self._handlers` |
| Añadir un detector | Un módulo en `vision/` y su registro en `ejecutar_deteccion()` |
| Cambiar colores o sensibilidad de la visión | `vision/colores.py` y las constantes de cada detector |
| Cambiar lo que se ve en pantalla | `HUD` en `interfaz_3_expo.py` |
| Corregir ejes invertidos, escalas o topics | `bebop_ros.py` |
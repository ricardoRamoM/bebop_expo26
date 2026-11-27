#!/usr/bin/env python3
"""
Modificado por ultima vez en IMAV 2026 23 de septiembre de 2026

misiones_3_expo.py - Definicion declarativa de las misiones IMAV 2026.

Este archivo contiene SOLO datos y constantes:
    - El enum Estado con todos los estados del dron.
    - El dataclass Paso y la lista de cada mision.
    - Todas las constantes de vuelo (tiempos, velocidades, umbrales).

La logica de ejecucion (handlers, FSM, main) vive en mision_imav_3.py.
Este archivo NO importa mision_imav_3.py: la separacion es deliberada.

Para añadir una mision nueva:
    1. Define su lista de Pasos abajo.
    2. Añadela al dict MISIONES.
    3. Añade una tecla en TECLAS_MISION (o llamala desde codigo).

Para combinar misiones existentes, es concatenacion pura:
    MISION_CAJAS_ARUCO = MISION_CAJAS + MISION_ARUCO
    MISION_MIXTA       = MISION_CAJAS + MISION_ARUCO + MISION_VENTANAS
    MISION_SOLO        = MISION_CAJAS
No hace falta tocar el motor ni el tick ni los handlers.
"""

from dataclasses import dataclass, field
from enum import Enum, auto

# ─── ESTADOS ──────────────────────────────────────────────────────────────────────────────────
class Estado(Enum):
    # --- Tests en tierra (tampoco son pasos de mision) ---
    TEST_GIMBAL = auto()
    TEST_CAJAS = auto()
    TEST_ARUCO = auto()
    TEST_VENTANA = auto()
    TEST_BARRAS = auto()

    # --- Framework (los gestiona el motor, no son pasos de mision) ---
    IDLE = auto()
    DESPEGUE = auto()
    ATERRIZAJE = auto()
    FIN = auto()
    CONTROL_PILOTO = auto()
    MANUAL = auto()
    SECUENCIA = auto()
    

    # --- Pasos de mision ---
    SOLO_VUELO = auto()

    # CAJAS
    CAJAS_SOLO = auto()
    CAJAS_BARRIDO = auto()
    CAJAS_LATERAL = auto()          # <-- NUEVO

    IR_A_CAJAS = auto()
    SALIR_CAJAS = auto()
    

    #ARUCO
    ARUCO_SOLO = auto()
    ARUCO_ALINEAR = auto()
    TEST_ALTURA_ARUCO = auto()
    ARUCO_ATERRIZAR = auto()      # <-- nuevo (tecla l)
    AVANZAR_ARUCO = auto()
    AVANZAR_HACIA_ARUCO = auto()   # <-- nuevo: avance continuo, para al detectar

    #OBSTACULOS
    VENTANA_SOLO = auto()
    BARRAS_SOLO = auto()
    MULTI_CAJAS_SOLO = auto()     # <-- nuevo (tecla n)
    
    #Auxiliares
    VOLVER_YAW = auto()
    GIRO_TEST = auto()          # <-- nuevo

    MOVIMIENTO_CUARTO_OSCURO = auto()   # <-- nuevo
    OBSTACULOS_SOLO  = auto()
    ARUCO_CENTRAR = auto()
    ESPERAR = auto()
    TEST_GIMBAL_POSES = auto()       # <-- nuevo, prueba de gimbal en tierra
    TEST_BEBES = auto()

    GIRAR_GRADOS = auto()      # <-- NUEVO: giro relativo con timeout





ESTADOS_TEST = frozenset({
    Estado.TEST_GIMBAL,
    Estado.TEST_CAJAS, Estado.TEST_ARUCO,
    Estado.TEST_VENTANA, Estado.TEST_BARRAS,
    Estado.TEST_GIMBAL_POSES,        # <-- nuevo
    Estado.TEST_BEBES,
})


# *******************************************************************************************
V_ATERRIZAJE_LENTO        = 0.30   # stick vertical de bajada lenta
ALTURA_ATERRIZAJE_LENTO_M = 0.50   # por debajo de aquí se suelta land
T_ATERRIZAJE_LENTO_MAX    = 15.0   # techo del descenso lento
T_ATERRIZAJE_FINAL        = 10.0   # ventana para que land termine

# =====================================================================================
# === 5. CONTROL DE CENTRADO ==========================================================
# =====================================================================================
# Lazo proporcional comun a todos los centrados con vision.
# (mision_imav_3: centrado(), centrado_frente(), centrado_barras())
KP_CENTRADO = 0.00035       # se queda igual
DEADBAND_PX = 40            # antes 25
SALIDA_MAX_CENTRADO = 0.08  # igual
FRAMES_CENTRADO_OK = 5      # antes 8



# *******************************************************************************************
# ==================== CONSTANTES DE VUELO ====================
# Aqui vive TODO lo que se puede querer afinar sin tocar la FSM.
# Si el valor afecta a una mision concreta, va aqui.
# Organizacion:
#   1. GENERALES        (tiempos y velocidades transversales a todo)
#   2. YAW DE DESPEGUE  (GIRO_TEST + VOLVER_YAW)
#   3. MANUAL           (teclado, mision MANUAL)
#   4. ARUCO            (base + ARUCO_SOLO + ARUCO_ALINEAR + TEST_ALTURA)
#   5. CONTROL          (centrado proporcional + umbrales de seguridad)
#   6. VENTANAS
#   7. BARRAS
#   8. CAJAS
#   9. MULTI_CAJAS      (mision + test de vision asociado)

# Giro tras detener
GRADOS_GIRO_AVANZAR_HACIA_ARUCO       = 0.0    # solo se usa con modo_giro="heading"
T_GIRO_AVANZAR_HACIA_ARUCO            = 8.0     # timeout del giro
TOL_GIRO_AVANZAR_HACIA_ARUCO          = 8.0     # tolerancia de brujula (heading)

# =====================================================================================
# === 4.b MOVIMIENTO CUARTO OSCURO ====================================================
# =====================================================================================
# Tras centrarse en la ventana azul:
#   avanza 1 s -> orienta gimbal -> espera 5 s -> retrocede 1 s
#   -> derecha 0.5 s -> aterriza.
# Todos los sticks de traslacion usan la misma velocidad (0.10), igual que
# la secuencia personalizada (V_AVANCE_INICIAL) para tener una referencia
# comun de "0.1 = 60 cm/s aprox".

# Gimbal: posicion "vertical y horizontal" predefinida.
# Si tu gimbal solo admite pitch (lo unico expuesto en control_dron por
# ahora es gimbal_pitch), el yaw se ignora. Si añades gimbal_yaw(),
# descomenta la llamada en el handler.
GIMBAL_CUARTO_OSCURO_PITCH   = -75.0   # grados (negativo = hacia abajo)
#GIMBAL_CUARTO_OSCURO_YAW     = 0.0     # grados; solo si hay control de yaw

T_ESPERA_ENTRE_PASOS = 5.0
T_ESTABILIZAR_POST_SUBIDA = 5.0

# Limites del gimbal del DJI Mini 3 Pro (y del clamp en control_dron.py):
#   pitch: -90 .. +20   (GIMBAL_PITCH_MIN / GIMBAL_PITCH_MAX)
#   yaw:   -30 .. +30   (GIMBAL_YAW_MIN / GIMBAL_YAW_MAX)
# Dejo un margen de 5 grados para no saturar los topes del gimbal.
# ()
GIMBAL_CUARTO_OSCURO_POSES = [
    ( -50.0, -30.0),   # pitch abajo, yaw al tope izquierda
    ( -60.0,  30.0),   # pitch abajo, yaw centro
    ( -70.0, -30.0),   # pitch abajo, yaw al tope derecha
    ( -80.0, -30.0),   # vuelve al centro
]

T_ESPERA_POSE_CUARTO_OSCURO = 0.5
T_GIMBAL_POSE_CUARTO_OSCURO = 2.0   # s para que el gimbal llegue


# Planes de entrada/salida del cuarto. Misma estructura:
#   (direccion, n_impulsos), direccion in {"adelante","atras","derecha","izquierda"}
# Se recorren en orden, un impulso tras otro, sin pausa entre ellos.
PLAN_ENTRADA_CUARTO_OSCURO = [
    ("adelante", 4),     # entra al cuarto
]

# 90 cm v=0.05 t=0.75 2 impulsos
# 120-140 cm v=0.05 t=0.75 3 impulsos
# 140- 170 cm v=0.05 t=0.75 4 impulsos muy inconsistente en la distancia

# 120 cm v=0.05 t=1 2 impulsos
# 180 cm v=0.05 t=1 3 impulsos
# 220-240 cm v=0.05 t=1 4 impulsos

PLAN_SALIDA_CUARTO_OSCURO = [
    ("atras",  4),  # 
    ("derecha", 2), # 30/40 cm v=0.05 t = 0.75 2 impulsos
]
# Velocidad y duracion de CADA impulso (compartidas por entrada y salida).
#   Stick por impulso = V_SALIDA_CUARTO_OSCURO
#   Duracion por impulso = T_IMPULSO_CUARTO_OSCURO segundos
# Si quieres velocidades distintas para entrada y salida, cambia
# el valor por defecto con params en el Paso (ver mas abajo).
V_SALIDA_CUARTO_OSCURO  = 0.05 #
T_IMPULSO_CUARTO_OSCURO = 1.0  #


# --- Test de bebes (tecla i) ---
GIMBAL_BEBES_PITCH = -75.0    # abajo
GIMBAL_BEBES_YAW   = 20.0     # + = derecha; rango util 15-25

# Cuarto oscuro: observacion de bebes
#FRAMES_BEBES_CONFIRMADO_CUARTO = 3      # frames seguidos con total>0
T_OBSERVAR_BEBES_CUARTO       = 8.0     # s maximos parado observando
T_SIN_BEBES_MAX_CUARTO        = 20.0    # s maximos buscando bebes antes de salir


# *************************************************************************************
# --- Misión 1 Obstáculos (tecla o) ---
# *************************************************************************************
COLORES_VENTANA_AZUL            = ("azul")
V_BUSQUEDA_VENTANA_AZUL         = 0.06
FRAMES_VENTANA_AZUL_CONFIRMADO  = 3
TIMEOUT_BUSQUEDA_VENTANA_AZUL   = 15.0
T_ESPERA_CENTRADO_VENTANA_AZUL  = 3.0
ALTURA_OBSTACULOS_M             = 1.20
V_SUBIDA_OBSTACULOS             = 0.10

V_OBST_AVANCE_FINO       = 0.05
T_OBST_AVANCE_090        = 1.60
T_OBST_AVANCE_240        = 4.20

ALTURA_OBSTACULOS_ALT_M  = 1.50
V_SUBIDA_OBST_ALT        = 0.10
T_SUBIDA_OBST_ALT_MAX    = 3.0
V_DESCENSO_OBST_BARRAS   = 0.05
T_DESCENSO_OBST_BARRAS   = 8.0

COLORES_BARRA_AZUL_OBST           = ("azul",)
FRAMES_BARRA_AZUL_OBST_CONFIRMADO = 2
TIMEOUT_BUSQUEDA_BARRA_AZUL_OBST  = 15.0
T_ESPERA_CENTRADO_BARRA_OBST      = 3.0

V_OBST_SALIDA_DERECHA    = 0.05
T_OBST_SALIDA_DERECHA    = 3.0




# =====================================================================================
# === 1. GENERALES ====================================================================
# =====================================================================================

# --- Tiempos generales ---
# (mision_imav_3: framework, despegue, aterrizaje, varios handlers)
T_DESPEGUE = 6.0             # NO BAJAR: ver nota del encabezado del motor
T_AVANCE_INICIAL = 1.0
T_ESTACIONARIO = 2.0        
T_GIMBAL = 6.0                 # s para que el gimbal del Bebop llegue a su posición
T_GIMBAL_SETTLE = T_GIMBAL     # alias: mismo valor, nombre más descriptivo
T_TEST_CAMARA = 3.0
T_PASO_MAX = 25.0             # techo de seguridad por paso
T_ATERRIZAJE = 8.0
T_REINTENTO_LAND = 5.0
T_ATERRIZAJE_MAX = 20.0

# --- Velocidades de maniobra generales---
# (mision_imav_3: fases "subir"/"buscar"/"descender" de varias misiones)
V_AVANCE_INICIAL = 0.12
V_BUSQUEDA = 0.08
V_DESCENSO = 0.3 # listo

# --- Timeouts generales de busqueda / centrado / descenso ---
TIMEOUT_BUSQUEDA = 45.0
TIMEOUT_CENTRADO = 20.0
TIMEOUT_DESCENSO = 40.0

# --- Umbrales de deteccion de aterrizaje ---
UMBRAL_ALTURA_ATERRIZADO = 0.15
UMBRAL_QUIETO = 0.08

# =====================================================================================
# === 2. YAW DE DESPEGUE (GIRO_TEST tecla y, y VOLVER_YAW) ============================
# =====================================================================================
T_GIRO_TEST_S = 5.0
V_GIRO_TEST   = 0.15          # stick de giro continuo (lento, como el de busqueda)
TOL_GIRO_DESPEGUE = 12.0
T_GIRO_DESPEGUE_MAX = 8.0

# =====================================================================================
# === 3. MODO MANUAL (tecla 9) ========================================================
# ====================================================================================
V_MANUAL_AVANCE = 0.08
V_MANUAL_LATERAL = 0.15
V_MANUAL_VERTICAL = 0.15
V_MANUAL_GIRO = 0.10
T_PULSO_MANUAL = 0.6

# =====================================================================================
# === 4. ARUCO ========================================================================
# =====================================================================================
# --- IDs de los 4 ArUcos del escenario ---
ARUCO_ID_DESPEGUE     = 0   # marcador de despegue (bajo el dron al arrancar)
ARUCO_ID_ATERRIZAJE   = 1   # marcador de aterrizaje final
ARUCO_ID_CAJAS        = 2   # marcador para llegar a la zona de cajas
ARUCO_ID_SALIDA       = 3   # marcador al salir de cajas
ARUCO_ID_EXPO       = 100   # marcador al salir de cajas

# Alias: default de los handlers que no reciben aruco_id por params.
# En las misiones usa SIEMPRE un ID concreto, no este alias
ARUCO_ID   = ARUCO_ID_EXPO

# Tamaño fisico de cada ArUco. Si todos son iguales (0.8 m), deja los
# cuatro a 0.8; si no, ajusta cada uno.
ARUCO_TAMANOS_M = {
    ARUCO_ID_DESPEGUE:      0.62,
    ARUCO_ID_ATERRIZAJE:    0.62,
    ARUCO_ID_CAJAS:         0.62,
    ARUCO_ID_SALIDA:        0.62,
    ARUCO_ID_EXPO:          0.18,
}

ALTURA_ATERRIZAJE_M = 2.0     # z de solvePnP para soltar Land

# --- Mision ARUCO_SOLO (tecla 5) ---
V_SUBIDA_ARUCO = 0.30
T_SUBIDA_ARUCO = 1.5 #3.5
FRAMES_ARUCO_CONFIRMADO = 2 # 3
TIMEOUT_BUSQUEDA_ARUCO = 10.0

# --- Mision ARUCO_ALINEAR (tecla u) ---
V_BUSQUEDA_ARUCO_ALINEAR = 0.1

ANGULO_OBJETIVO_ARUCO   = -90.0
TOL_GIRO_ARUCO          = 8.0
KP_GIRO_ARUCO           = 0.006
V_GIRO_MAX_ARUCO        = 0.15
V_GIRO_MIN_ARUCO        = 0.03
TIMEOUT_ALINEAR_ARUCO   = 15.0
T_ESPERA_ALINEADO       = 4.0
INVERTIR_GIRO_ARUCO     = False

# --- Test de altura con ArUco ---
ALTURA_ARUCO_MUESTRAS = 5
ALTURA_ARUCO_TOL_M = 0.05
T_VALIDAR_ALTURA_ARUCO = 8.0
T_ESPERA_ALTURA = 15.0

# --- AVANZAR_ARUCO (misma estructura de impulsos que IR_A_CAJAS) ---
V_AVANZAR_ARUCO                 = 0.10
T_IMPULSO_AVANZAR_ARUCO         = 1.0
T_PAUSA_AVANZAR_ARUCO           = 0.4
FRAMES_AVANZAR_ARUCO_CONFIRMADO = 2
AVANZAR_ARUCO_SKIP_DET          = 0
GRADOS_GIRO_AVANZAR_ARUCO       = 90.0
T_GIRO_AVANZAR_ARUCO            = 8.0

AVANZAR_ARUCO_PLAN = [
    ("adelante", 6),
    # ("girar", 1),
    # ("adelante", 3),
]



# --- Mision ARUCO_ATERRIZAR (tecla l) - plataforma con movimiento lateral ---
# Flujo simplificado: subir -> gimbal abajo fijo -> buscar (avance lento)
#                    -> descender centrado en 2 ejes -> Land por z.
# Ya NO se usa gimbal oblicuo progresivo: la plataforma se mueve poco y
# despacio, asi que desde la altura inicial con gimbal abajo el marcador
# se mantiene en el FOV durante todo el descenso.
ALTURA_AA_M             = 1.0
V_SUBIDA_AA             = 0.10
T_SUBIDA_MAX_AA         = 5.0
T_MAX_ARUCO_ATERRIZAR   = 90.0

# Gimbal: fijo abajo durante toda la fase (gimbal_abajo()).
# (Antes habia una rampa -60 -> -90; ya no se usa.)
#GIMBAL_AA_INICIAL       = -60.0
#GIMBAL_AA_FINAL         = -90.0
#GIMBAL_AA_PASO_MIN      = 3.0
#GIMBAL_AA_PASO_MAX      = 9.0
#KP_GIMBAL_AA            = 0.04
#T_GIMBAL_CMD_AA         = 0.6

# Busqueda
V_BUSQUEDA_AA           = 0.04
TIMEOUT_BUSQUEDA_AA     = 15.0
FRAMES_AA_CONFIRMADO    = 3
T_TOLERANCIA_PERDIDA_AA = 0.3     # miss suelto del tracker != perdido

KP_LATERAL_AA           = 0.0001
SALIDA_MAX_LATERAL_AA   = 0.06
KP_AVANCE_AA            = 0.0001
SALIDA_MAX_AVANCE_AA    = 0.08
DEADBAND_AA_PX          = 25


# Descenso y disparo de Land
V_DESCENSO_AA           = 0.04
Z_ATERRIZAR_AA          = 0.55    # m (z solvePnP, gimbal -90) -> Land
Z_PERDIDA_ATERRIZA_AA   = 0.65    # si se pierde por debajo -> Land igual
T_RECUPERAR_AA          = 3.0     # perdida alta: hover breve y luego Land






# =====================================================================================
# === 6. MISION VENTANAS (tecla w) ====================================================
# =====================================================================================
FRAMES_VENTANA_CONFIRMADO = 3
TIMEOUT_BUSQUEDA_VENTANA = 10.0
T_ESPERA_CENTRADO_VENTANA = 4.0





# =====================================================================================

# --- IR_A_CAJAS ---
V_IR_A_CAJAS                 = 0.1
T_IMPULSO_IR_A_CAJAS         = 0.5    # duracion de un impulso (s)
T_PAUSA_IR_A_CAJAS           = 0.4    # pausa para deteccion entre impulsos
FRAMES_IR_A_CAJAS_CONFIRMADO = 2      # frames consecutivos para confirmar ArUco
IR_A_CAJAS_SKIP_DET          = 1     # primeros impulsos sin deteccion
GRADOS_GIRO_IR_A_CAJAS       = 90.0   # giro al llegar al bloque "girar"
T_GIRO_IR_A_CAJAS            = 8.0
ALTURA_IR_A_CAJAS_M      = 1.50
V_SUBIDA_IR_A_CAJAS      = 0.10
T_SUBIDA_MAX_IR_A_CAJAS  = 4.0

# ******************************************* *******************************************
# ******************************************* *******************************************
# ******************************************* *******************************************
# ******************************************* *******************************************
# *******************IMPULSOS******* *******************************************
# --- IR_A_CAJAS (usa la misma estructura de impulsos que BARRIDO) ---
# Cada bloque es ("direccion", n_impulsos). Direcciones validas:
#   "adelante" -> N impulsos de avance recto
#   "girar"    -> gira grados_giro (el segundo campo se ignora, es 1)
IR_A_CAJAS_PLAN = [
    ("adelante", 1),      # 6 impulsos de avance recto
    ("girar",    1),      # girar grados_giro (por defecto 90)
    ("adelante", 1),      # 1 impulsos mas tras el giro
]


# --- SALIR_CAJAS (misma estructura de impulsos que IR_A_CAJAS) ---
V_SALIR_CAJAS                 = 0.10
T_IMPULSO_SALIR_CAJAS         = 0.5    # duracion de un impulso (s)
T_PAUSA_SALIR_CAJAS           = 0.4    # pausa de deteccion entre impulsos
FRAMES_SALIR_CAJAS_CONFIRMADO = 2      # frames consecutivos para confirmar ArUco
SALIR_CAJAS_SKIP_DET          = 1      # primeros impulsos sin deteccion
GRADOS_GIRO_SALIR_CAJAS       = 90.0   # giro si el bloque "girar" aparece
T_GIRO_SALIR_CAJAS            = 8.0    # timeout del giro por brujula

# Plan de bloques: [("adelante", n), ("girar", 1), ("adelante", m), ...]
SALIR_CAJAS_PLAN = [
    ("derecha", 1),       # 2 impulsos laterales derecha
    ("girar",   1),       # giro de 180 grados
]
GRADOS_GIRO_SALIR_CAJAS = 180.0

# =======================================================================================
# --- Mision CAJAS_BARRIDO (tecla g) ---
# =======================================================================================
# Serpentina por impulsos, gimbal abajo, una caja a la vez.
# Cada "bloque" define una dirección y cuántos impulsos se dan en ella.
# Entre impulso e impulso hay una pausa de detección; si se confirma
# caja (BARRIDO_FRAMES_CONFIRMADO frames seguidos) se interrumpe el
# barrido, se centra, se desciende, se espera el térmico y se sube.
# Al volver del ciclo de visita, el barrido REINICIA desde el bloque 0.
#
# Secuencia (vista desde arriba):
#   adelante 0.5m -> derecha 2m (5) -> adelante 0.5m -> izquierda 2m (5)
#   -> adelante 0.5m -> derecha 2m (5) -> adelante 0.5m -> FIN
#
# Cada bloque es ("direccion", n_impulsos). Direcciones válidas:
#   "adelante" (0.5m por impulso), "derecha" / "izquierda" (0.4m por impulso).

BARRIDO_BLOQUES = [
    ("adelante",  1), 
    ("derecha",   6),
    ("adelante",  1),
    ("izquierda", 6),
    ("adelante",  1),
    ("derecha",   6),
    ("adelante",  1),
]

ALTURA_BARRIDO_M          = 1.10
V_SUBIDA_BARRIDO          = 0.10
T_SUBIDA_MAX_BARRIDO      = 3.0

# --- Impulsos ---
# Stick de avance/lateral. Referencia: secuencia personalizada (0.10).
BARRIDO_V_AVANCE          = 0.1
BARRIDO_V_LATERAL         = 0.33
# Duración de un impulso. Ajusta empíricamente: con stick 0.10 y
# ESCALA_VELOCIDAD 0.5, un impulso de 0.4s debería dar ~0.4-0.5m.
BARRIDO_T_IMPULSO_S       = 0.40
# Pausa entre impulsos para detección.
BARRIDO_T_PAUSA_S         = 0.90
# Frames consecutivos de detección para confirmar caja.
BARRIDO_FRAMES_CONFIRMADO = 2
BARRIDO_IMPULSOS_SKIP_DET = 4
BARRIDO_KP_CENTRADO         = 0.00020   # 40% mas suave
BARRIDO_SALIDA_MAX_CENTRADO = 0.05      # tope de stick por eje
BARRIDO_DEADBAND_PX         = 45        # mas permisivo que 25
BARRIDO_FRAMES_CENTRADO_OK  = 3         # menos exigente que 8

# --- Visita de la caja ---
BARRIDO_FRAMES_CAJA       = 3     # confirmacion al centrar (reusa CAJAS)
T_DESCENSO_BARRIDO        = 3.5   # igual que T_DESCENSO_CAJAS
V_DESCENSO_BARRIDO        = 0.06
TIMEOUT_DESCENSO_BARRIDO  = 4.0
T_TERMICO_S               = 10.0

N_CAJAS_OBJETIVO_BARRIDO  = 3

# =====================================================================================
# --- Mision CAJAS_LATERAL (tecla n) ---                                            # <-- NUEVO
# =====================================================================================
# El dron YA ESTA EN EL AIRE cuando arranca. No hay fase de subida inicial.
# Baja gimbal, busca la caja avanzando LATERALMENTE a la derecha, centra,
# desciende centrando, hover 15 s centrado, sube a altura de mision,
# 3 impulsos laterales a la derecha, Land.
#
# Reutiliza el lazo generico self.centrado() para que el descenso y el
# hover mantengan la caja centrada en los dos ejes, igual que CAJAS_SOLO
# (tecla 4). La diferencia con CAJAS_SOLO es:
#   - no hay fase subir al principio (ya estamos en el aire);
#   - la busqueda es LATERAL a la derecha, no avance frontal;
#   - el final es salida lateral (N impulsos) en vez de retroceso;
#   - si pierde la caja en "recuperar", sube a altura de mision y hace
#     la salida lateral antes de aterrizar (en vez de retroceder).

V_BUSQUEDA_LATERAL_CAJAS        = 0.04    # stick lateral de busqueda
T_BUSQUEDA_LATERAL_CAJAS_MAX    = 15.0    # timeout de la busqueda
FRAMES_CAJA_LATERAL_CONFIRMADO  = 3       # frames seguidos para confirmar caja

ALTURA_CAJAS_LATERAL_M          = 1.30    # altura objetivo en subir_vuelta
V_SUBIDA_LATERAL_CAJAS          = 0.10
T_SUBIDA_MAX_LATERAL_CAJAS      = 5.0

V_DESCENSO_LATERAL_CAJAS        = 0.05
T_DESCENSO_LATERAL_CAJAS        = 5.0
TIMEOUT_DESCENSO_LATERAL_CAJAS  = 8.0

T_ESPERA_SOBRE_CAJA_LATERAL     = 15.0    # hover sobre la caja
T_RECUPERAR_CAJA_LATERAL        = 10.0    # si pierde la caja, hover y luego salida

# Salida lateral final (sustituye al retroceso de CAJAS_SOLO)
CAJAS_LATERAL_N_IMPULSOS        = 3       # numero de impulsos a la derecha
CAJAS_LATERAL_T_IMPULSO         = 0.5     # s por impulso
CAJAS_LATERAL_V_LATERAL         = 0.10    # stick lateral de cada impulso



# ==================== 9. MISION MULTI_CAJAS (tecla n) ====================
# Visita las cajas una por una:
#   1. Sube a altura segura (2m) y gimbal a -45.
#   2. Yaw lento hasta ver cajas. Selecciona la de mayor area.
#   3. Centrado iterativo: si la caja esta ARRIBA de cy -> avanzar;
#      si esta centrada lateralmente -> bajar gimbal en pasos de -9
#      hasta -90; si esta ABAJO de cy -> bajar gimbal (nunca retroceder).
#   4. Descender centrado (mismo patron que mision CAJAS), hover, subir.
#   5. Gimbal a -60, reset tracker, yaw lento para las otras 2.
#   6. Repite desde (3) hasta visitar N_CAJAS_OBJETIVO.

# --- Test de vision multi-cajas (tecla c) ---
T_TEST_MULTI_CAJAS = 30.0
GIMBAL_MULTI_CAJAS = -45.0    # gimbal del test de deteccion

# --- Mision ---
ALTURA_MULTI_CAJAS_M = 1.50       # altura de mision (subida segura)
V_SUBIDA_MULTI = 0.10
T_SUBIDA_MAX_MULTI = 5.0         # techo de subida (no objetivo)

GIMBAL_MULTI_INICIAL     = -45.0
GIMBAL_MULTI_REENCUENTRO = -60.0
GIMBAL_MULTI_PASO        = -9.0   # paso unico: ni grueso ni fino
GIMBAL_MULTI_FINAL       = -90.0

N_CAJAS_OBJETIVO = 3
FRAMES_MULTI_CAJA_CONFIRMADO = 3
T_BUSQUEDA_MULTI_CAJAS = 25.0
V_YAW_BUSQUEDA_MULTI = 0.15
T_RECUPERAR_MULTI_CAJAS = 4.0

# --- Tracking de cajas entre frames ---
UMBRAL_TRACKING_PX = 120.0
T_TRACK_MEMORIA_S = 1.5

# --- Overrides del detector ---
MULTI_CAJA_N_CANDIDATOS = 3
MULTI_CAJA_USAR_AREA_RELATIVA = False
MULTI_CAJA_TOL_ASPECT_MULT = 1.0

# --- Centrado especifico de MULTI_CAJAS ---
# Tolerancias mas permisivas que el centrado generico: aqui solo
# necesitamos "apuntar bien" antes de bajar gimbal o descender, no
# centrado fino. KP y salida maxima menores por la misma razon.
KP_CENTRADO_MULTI         = 0.00020
SALIDA_MAX_CENTRADO_MULTI = 0.05
DEADBAND_MULTI_PX         = 50    # tolerancia lateral (permisiva)
UMBRAL_Y_MULTI_PX         = 70    # tolerancia vertical (permisiva)

# Avance lento durante el acercamiento. Menor que V_AVANCE_CAJAS (0.04)
# porque se aplica muchas veces seguidas en pasos cortos.
V_AVANCE_MULTI            = 0.03

# --- Vuelo multi-caja: barrido panoramico (no implementado, Pasos 2-3) ---
ALTURA_PANORAMICA_M = 2.2          # altura para ver las 3 a la vez
PASO_YAW_BARRIDO_DEG = 30.0        # grados por paso del barrido
T_PAUSA_BARRIDO_S = 1.0            # pausa antes de leer deteccion
AREA_CAJA_CERCA_PX = 12000.0       # area px2 para "caja alcanzada" (calibrar)
ALTURA_SOBRE_CAJA_M = 0.40         # altura del sensor termico
T_TERMICO_S = 15.0                 # espera del sensor



# --- Ajustes de descenso y salida final de MULTI_CAJAS ---
# Descenso lento manteniendo centrado en 2 ejes (usa centrado_barr,
# el mismo de CAJAS_BARRIDO, para conservar la distancia a la caja).
V_DESCENSO_MULTI          = 0.03    # antes reusaba V_DESCENSO_CAJAS = 0.05
# Hover largo sobre la caja tras el descenso.
T_ESPERA_SOBRE_CAJA_MULTI = 40.0    # antes T_ESPERA_CAJAS = 3.0
# Salida final: 2 impulsos laterales a la derecha, luego Land.
MULTI_SALIDA_N_IMPULSOS   = 2
MULTI_SALIDA_T_IMPULSO    = 0.5
MULTI_SALIDA_V_LATERAL    = 0.10









# ───────────────────────────────────────────────────────────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
# ─── PASO + MISIONES (lo que tocas al añadir misiones) ─────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
# Cada MISION_* es una lista de Paso(estado, timeout=..., params={...}) que el motor
# recorre en orden con _avanzar_paso(). El timeout por defecto es T_PASO_MAX.
#
# Para añadir una mision nueva:
#   1. Define su lista MISION_* abajo.
#   2. Añadela al dict MISIONES.
#   3. Añade una tecla en TECLAS_MISION.
# Para combinar misiones ya existentes es concatenacion pura:
#   MISION_CAJAS_ARUCO = MISION_CAJAS + MISION_ARUCO
#   MISION_MIXTA       = MISION_CAJAS + MISION_ARUCO + MISION_VENTANAS

@dataclass
class Paso:
    """Una etapa atomica de una mision."""
    estado: Estado
    timeout: float = T_PASO_MAX
    params: dict = field(default_factory=dict)

# *************************************************************************************
# *** 1. FRAMEWORK / BASICAS 
# *************************************************************************************
# --- Mision: solo despegar y quedarse estacionario ---
MISION_SOLO_VUELO = [
    Paso(Estado.SOLO_VUELO),
]

# --- Mision: control manual por teclado ---
MISION_MANUAL = [
    Paso(Estado.MANUAL),
]

#### MISION 1
#SECUENCIA_PERSONALIZADA = [
#    (1.0, {"arriba": -0.10}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
#    (2.0, {}),
#    (1.0, {"adelante": -0.10}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
#    (2.0, {}),
#]    

SECUENCIA_PERSONALIZADA = [
    (0.5, {"adelante": 0.10}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    (2.0, {}),
    (0.5, {"derecha": 0.10}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    (2.0, {}),
]    

# --- Mision: secuencia personalizada ---
MISION_SECUENCIA = [
    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_PERSONALIZADA}),
]

# *************************************************************************************
# *** 2. ARUCO 
# *************************************************************************************

# --- Mision ArUco simple: sube, busca, centra y aterriza (tecla 5) ---
# Estados: ARUCO_SOLO
MISION_ARUCO = [
    Paso(Estado.ARUCO_SOLO, params={"aruco_id": ARUCO_ID_EXPO}),
]

# --- ArUco + giro a eje del marcador (tecla u) ---
MISION_ARUCO_ALINEAR = [
    Paso(Estado.ARUCO_ALINEAR, params={"aruco_id": ARUCO_ID_EXPO}),
]

# --- Test de altura contra ArUco (tecla m) ---
MISION_TEST_ALTURA = [
    Paso(Estado.TEST_ALTURA_ARUCO, params={"aruco_id": ARUCO_ID_EXPO}),
]


# --- ArUco con aterrizaje sobre plataforma movil (tecla l) ---
MISION_ARUCO_ATERRIZAR = [
    Paso(Estado.ARUCO_ATERRIZAR, params={"aruco_id": ARUCO_ID_ATERRIZAJE}),
]

# *************************************************************************************
# *** 3. VISION A COLOR / ESTRUCTURA 
# *************************************************************************************

# --- Mision VENTANAS: centra la ventana con gimbal al frente (tecla w) ---
MISION_VENTANAS = [
    Paso(Estado.VENTANA_SOLO, params={"colores": COLORES_VENTANA_AZUL}),
]


COLORES_BARRA_ROJO  = ("rojo",)
COLORES_BARRA_VERDE = ("verde",)



# --- Mision BARRAS: pasa por encima (rojo) o debajo (verde/azul) de la barra ---
# Estados: BARRAS_SOLO. Los colores viajan por params, no por mision distinta.
MISION_BARRAS_ROJO = [
    Paso(Estado.BARRAS_SOLO, params={"colores": COLORES_BARRA_ROJO}),
]
MISION_BARRAS_VERDE = [
    Paso(Estado.BARRAS_SOLO, params={"colores": COLORES_BARRA_VERDE}),
]



# *************************************************************************************
# *** 4. CAJAS 
# *************************************************************************************




# --- Mision MULTI_CAJAS: visita N cajas una por una (tecla n) ---
# Estados: MULTI_CAJAS_SOLO
# Los overrides del detector viajan por params (n_candidatos, usar_area_relativa,
# tol_aspect_mult) para que el handler no tenga que consultar el nombre de mision.

MISION_MULTI_CAJAS = [
    Paso(Estado.MULTI_CAJAS_SOLO, params={
        "n_candidatos": MULTI_CAJA_N_CANDIDATOS,
        "usar_area_relativa": MULTI_CAJA_USAR_AREA_RELATIVA,
        "tol_aspect_mult": MULTI_CAJA_TOL_ASPECT_MULT,
    }),
]



# --- Mision CAJAS_LATERAL: dron ya en el aire, busca lateral derecha,
#     centra, desciende, hover 15s, sube, sale 3 impulsos lateral derecha,
#     Land. (tecla n) ---                                                     # <-- NUEVO
MISION_CAJAS_LATERAL = [
    Paso(Estado.CAJAS_LATERAL),
]


MISION_CAJAS_BARRIDO = [
    Paso(Estado.CAJAS_BARRIDO),
    Paso(Estado.VOLVER_YAW),
]

# *************************************************************************************
# === 5. TEST DE SISTEMA (no son misiones de competicion) 
# *************************************************************************************

# --- Test GIRO_TEST + VOLVER_YAW (tecla y) ---
# Gira T_GIRO_TEST_S segundos a stick constante, luego vuelve al yaw de despegue.
# Sirve para validar el lazo de brujula en vuelo, fuera de una mision.
MISION_TEST_VOLVER_YAW = [
    Paso(Estado.GIRO_TEST),     # gira 5 s
    Paso(Estado.VOLVER_YAW),    # vuelve al yaw inicial
]

# *************************************************************************************
# === 6. Versiones finales 
# *************************************************************************************

# --- Avance recto continuo hasta detectar ArUco y luego giro ---
# modo_giro:
#   "heading" -> tras parar, gira GRADOS_GIRO_AVANZAR_HACIA_ARUCO con brujula
#   "aruco"   -> tras parar, gira buscando el marcador con yaw lento


MISION_CUARTO_OSCURO = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
        "aruco_id":   ARUCO_ID_CAJAS, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE
        "modo_giro":  "heading",
        "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
        "direccion":   "adelante", 
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_CAJAS}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.SECUENCIA),
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    Paso(Estado.VENTANA_SOLO, params={"colores": COLORES_VENTANA_AZUL}),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.MOVIMIENTO_CUARTO_OSCURO, params={
        "detectar_bebes": True,          # <-- nuevo
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.VOLVER_YAW),    # vuelve al yaw inicial
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_CAJAS}), #ARUCO_ID_CAJAS
]

MISION_OBSTACULOS = [ #CUARTO OSCURO con aterrizaje
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
        "aruco_id":   ARUCO_ID_CAJAS, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE
        "modo_giro":  "heading",
        "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
        "direccion":   "adelante", 
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_CAJAS}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    Paso(Estado.VENTANA_SOLO, params={"colores": COLORES_VENTANA_AZUL}),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.MOVIMIENTO_CUARTO_OSCURO, params={
        "detectar_bebes": True,          # <-- nuevo
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.VOLVER_YAW),    # vuelve al yaw inicial
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_CAJAS}), #ARUCO_ID_CAJAS
    
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
        "aruco_id": ARUCO_ID_SALIDA,
        "direccion": "derecha",    # <- valor para ESTE otro paso
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_SALIDA}),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.VOLVER_YAW),
    
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
        "aruco_id": ARUCO_ID_ATERRIZAJE,
        "direccion": "atras",      # <- valor para ESTE otro paso
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    #Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_ATERRIZAJE}),

    Paso(Estado.ARUCO_ATERRIZAR, params={"aruco_id": ARUCO_ID_ATERRIZAJE}),
    

]
 
MISION_CAJAS_NAVEGADA = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
        "aruco_id":   ARUCO_ID_CAJAS, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE
        "modo_giro":  "heading",
        "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
    }),
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_CAJAS}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.VOLVER_YAW),
    Paso(Estado.SECUENCIA),

    Paso(Estado.ESPERAR, params={"t": 1.0}),
    Paso(Estado.CAJAS_LATERAL),

]

#Paso(Estado.CAJAS_BARRIDO),

MISION_CAJAS_ARUCO = [
        # 1. Ir a cajas (avanza recto, gira 90, un paso más)
    Paso(Estado.IR_A_CAJAS, params={
        "aruco_id":   ARUCO_ID_CAJAS,
        "modo_giro":  "heading",   # o "aruco" para girar con el marcador
    }),
        # 2. Algoritmo de cajas (busca, centra, desciende, sube, retrocede)
    Paso(Estado.CAJAS_BARRIDO),
        # 3. Alinearse con yaw de despegue antes de salir
    Paso(Estado.VOLVER_YAW),
        # 4. Salir de cajas moviéndose a la derecha + girar 180
    Paso(Estado.SALIR_CAJAS, params={
        "buscar_aruco": True,
        "aruco_id":     ARUCO_ID_SALIDA,
    }),
        # 5. Avanzar hacia el ArUco de aterrizaje
    Paso(Estado.AVANZAR_ARUCO, params={
        "aruco_id": ARUCO_ID_ATERRIZAJE,
    }),
        # 6. Aterrizar sobre el ArUco (reusa _h_aruco_solo)
    Paso(Estado.ARUCO_ATERRIZAR, params={
        "aruco_id": ARUCO_ID_ATERRIZAJE,
    }),
]


#*******************************************************************************************




# === 8. MISION CAJAS (tecla 4, y primera fase de cajas_aruco) ========================
# =====================================================================================
ALTURA_CAJAS_M = 1.5  # antes 1.3
V_SUBIDA_CAJAS = 0.30
T_SUBIDA_MAX_CAJAS = 10 # antes 3
V_AVANCE_CAJAS = 0.1
T_AVANCE_MAX_CAJAS = 2.0
FRAMES_CAJA_CONFIRMADO = 3
T_RECUPERAR_CAJA_CAJAS = 4.0

T_DESCENSO_CAJAS = 13
V_DESCENSO_CAJAS = 0.15
TIMEOUT_DESCENSO_CAJAS = 15.0
T_ESPERA_CAJAS = 3.0

V_RETROCESO_CAJAS = 0.10
T_RETROCESO_CAJAS = 3.0

# --- Altura objetivo al terminar el descenso sobre la caja ---
ALTURA_SOBRE_CAJA_M = 1.0   # altura estimada del dron sobre el suelo

# =====================================================================================
# === 2.b GIRAR_GRADOS (giro relativo con timeout) ====================================
# =====================================================================================
# Gira un angulo fijo (positivo = derecha / horario) usando la brujula
# como lazo cerrado. Si no cierra dentro del timeout, suelta sticks y
# sigue con el siguiente paso (no aborta la mision).
GIRAR_GRADOS_DEFAULT = 180.0     # grados por defecto (positivo = derecha)
GIRAR_GRADOS_TIMEOUT = 12.0      # s maximos intentando cerrar el giro


# --- AVANZAR_HACIA_ARUCO (avance recto continuo; para al confirmar marcador) ---
V_AVANZAR_HACIA_ARUCO                 = 0.10   # stick de avance continuo
T_MAX_AVANZAR_HACIA_ARUCO             = 10.0    # 10 en pruebas, le falto para llegar
FRAMES_AVANZAR_HACIA_ARUCO_CONFIRMADO = 3      # frames seguidos para "detectado"
GIMBAL_AVANZAR_HACIA_ARUCO            = "abajo" # "abajo" | "frente"

# --- AVANZAR_HACIA_ARUCO ---
ALTURA_AVANZAR_HACIA_ARUCO_M      = 1.5     # altura objetivo antes de avanzar
V_SUBIDA_AVANZAR_HACIA_ARUCO      = 2.0     # m/s de subida (igual que IR_A_CAJAS)
T_SUBIDA_MAX_AVANZAR_HACIA_ARUCO  = 5.0    # s de techo por si el barometro no sube
T_ESPERA_AVANZAR_HACIA_ARUCO      = 2.5     # s de hover final antes de pasar


# Dirección de avance continuo mientras busca el ArUco.
# Valores válidos: "adelante" | "atras" | "derecha" | "izquierda"
DIRECCION_AVANZAR_HACIA_ARUCO = "adelante"



#SECUENCIA_PERSONALIZADA = [
    #(1.0, {"derecha": 0.10}),  # lateral derecha  0.6m - 1 cuadrado de 60 cm- 1 seg a 0.1
    #(2.0, {}),
    #(1.0, {"adelante": 0.10}), # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(1.0, {}),
#]

SECUENCIA_CRUZAR = [
    (6, {"adelante": 0.1}),      # 6 queda encima de la caja
    (1.0, {}),
    #(1.0, {"adelante": 0.05}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(2.0, {}),
]

SECUENCIA_DERECHA = [
    (2.0, {"derecha": 0.1}),      # 0.025, 3s 1.5 cuadros
    (1.0, {}),
    #(1.0, {"adelante": 0.05}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(2.0, {}),
]

SECUENCIA_ABAJO = [
    (1.0, {"arriba": -0.1}),      # 0.025, 3s 1.5 cuadros
    (1.0, {}),
    #(1.0, {"adelante": 0.05}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(2.0, {}),
]


SECUENCIA_ATRAS = [
    (4.0, {"adelante": -0.1}),      # 0.025, 3s 1.5 cuadros
    (1.0, {}),
    #(1.0, {"adelante": 0.05}),      # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(2.0, {}),
]


# *************************************************************************************

MISION_AVANZAR_HACIA_ARUCO = [
    Paso(Estado.ESPERAR, params={"t": 2.0}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
            "aruco_id":   ARUCO_ID_EXPO, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE #ARUCO_ID_EXPO
            "modo_giro":  "heading",
            "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
            "direccion":  "atras", #"adelante", #
        }),
    Paso(Estado.ESPERAR, params={"t": 2.0}),

    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_EXPO}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 1.0}),


]




# --- Mision CAJAS: ---
#    centra una caja con gimbal abajo, desciende y vuelve al yaw 
# Estados: CAJAS_SOLO -> VOLVER_YAW
# VOLVER_YAW es framework: deja el heading como estaba al despegar.
MISION_CAJAS = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),
    
    # 3) Centrar en caja
    Paso(Estado.CAJAS_SOLO, {}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),

    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_ATRAS}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),


]

# =====================================================================================
# === 7. MISION BARRAS (teclas r / j / k) =============================================
# =====================================================================================
FRAMES_BARRAS_CONFIRMADO = 2
TIMEOUT_BUSQUEDA_BARRAS = 10.0
T_ESPERA_CENTRADO_BARRAS = 4.0
OFFSET_BARRA_FRAC = 0.30
COLORES_BARRA_AZUL  = ("azul",)

MISION_BARRAS_AZUL = [
    Paso(Estado.ESPERAR, params={"t": 2.0}),
    Paso(Estado.BARRAS_SOLO, params={"colores": COLORES_BARRA_AZUL}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),

    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_CRUZAR}),
    Paso(Estado.ESPERAR, params={"t": 1.0}),

]

# *************************************************************************************
# *** 7. RUTINA EXPO (tecla e) — demostración encadenada 
# *************************************************************************************
# Encadena los handlers que ya existen. No necesita estado nuevo ni handler nuevo:
# el motor los va llamando con _avanzar_paso() como cualquier otra misión.
# Ajusta/duplica pasos a gusto: es solo una lista.

MISION_RUTINA_EXPO = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_CRUZAR}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),
        
    # 3) Centrar en caja
    Paso(Estado.CAJAS_SOLO, {}),
    Paso(Estado.ESPERAR, params={"t": 5.0}),

    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
            "aruco_id":   ARUCO_ID_EXPO, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE #ARUCO_ID_EXPO
            "modo_giro":  "heading",
            "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
            "direccion":  "derecha",  #"atras", #"adelante", #izquierda
        }),
    Paso(Estado.ESPERAR, params={"t": 3.0}),
    
    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_EXPO}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 3.0}),

    #Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_ATRAS}),
    Paso(Estado.AVANZAR_HACIA_ARUCO, params={
            "aruco_id":   ARUCO_ID_ATERRIZAJE, #ARUCO_ID_CAJAS  #ARUCO_ID_ATERRIZAJE #ARUCO_ID_EXPO
            "modo_giro":  "heading",
            "grados_giro": GRADOS_GIRO_AVANZAR_HACIA_ARUCO,   # = 0.0 -> no gira
            "direccion":  "atras",  #"atras", #"adelante", #izquierda
        }),
    Paso(Estado.ESPERAR, params={"t": 3.0}),

    Paso(Estado.ARUCO_CENTRAR, params={"aruco_id": ARUCO_ID_ATERRIZAJE}), #ARUCO_ID_CAJAS
    Paso(Estado.ESPERAR, params={"t": 1.0}),
]

#SECUENCIA_PERSONALIZADA = [
    #(1.0, {"derecha": 0.10}),  # lateral derecha  0.6m - 1 cuadrado de 60 cm- 1 seg a 0.1
    #(2.0, {}),
    #(1.0, {"adelante": 0.10}), # avanza hacia adelante 0.6m - 1 cuadrados de 60 cm- 1 seg a 0.1
    #(1.0, {}),
#]

# SIN PATAS NI MECANISMO
# 0.5 s - 56 cm
# 0.75 s - 0.7
# 1 seg - 1.2m
# 1.5 s 1.75m


"""
MISION_RUTINA_EXPO = [
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    # 1) Ventana azul
    Paso(Estado.VENTANA_SOLO, params={"colores": COLORES_VENTANA_AZUL}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),

    # 2) Cruzar Ventana
    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_CRUZAR}),
    
    Paso(Estado.ESPERAR, params={"t": 1.0}),

    # 3) Centrar en caja
    Paso(Estado.CAJAS_SOLO, {}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),
    Paso(Estado.VOLVER_YAW, {}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),
    
    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_DERECHA}),
    Paso(Estado.ESPERAR, params={"t": 2.0}),

    Paso(Estado.CAJAS_SOLO, {}),
    Paso(Estado.ESPERAR, params={"t": 3.0}),

    Paso(Estado.SECUENCIA, params={"secuencia": SECUENCIA_ABAJO}),
    Paso(Estado.ESPERAR, params={"t": 5.0}),

    #Paso(Estado.GIRAR_GRADOS, params={"grados":  GIRAR_GRADOS_DEFAULT, "timeout": GIRAR_GRADOS_TIMEOUT}),
    #Paso(Estado.ESPERAR, params={"t": 5.0}),

    #Paso(Estado.BARRAS_SOLO, params={"colores": COLORES_BARRA_AZUL}),
    #Paso(Estado.ESPERAR, params={"t": 10.0}),

]"""
# *************************************************************************************
# *** REGISTRO DE MISIONES 
# *************************************************************************************
# nombre -> lista de Pasos. TECLAS_MISION mapea tecla -> nombre de aqui.

MISIONES = {
    "solo_vuelo":    MISION_SOLO_VUELO,
    "manual":        MISION_MANUAL,
    "secuencia":     MISION_SECUENCIA,

    "aruco_solo":    MISION_ARUCO,
    "aruco_alinear": MISION_ARUCO_ALINEAR,
    "test_altura":   MISION_TEST_ALTURA,
    "aruco_aterrizar": MISION_ARUCO_ATERRIZAR,  


    "ventanas":      MISION_VENTANAS,
    "barras":        MISION_BARRAS_ROJO,
    "barras_verde":  MISION_BARRAS_VERDE,
    "barras_azul":   MISION_BARRAS_AZUL,

    "cajas":         MISION_CAJAS, # MISION_CAJAS, *****************************************************************
    "multi_cajas":   MISION_MULTI_CAJAS,   
    "cajas_barrido": MISION_CAJAS_BARRIDO,

    "test_volver_yaw": MISION_TEST_VOLVER_YAW,      

    "cajas_aruco":   MISION_CAJAS_ARUCO,

    "cuarto_oscuro": MISION_CUARTO_OSCURO,
    
    "cajas_navegadas":         MISION_CAJAS_NAVEGADA, # MISION_CAJAS, *****************************************************************
    "cuarto_aterrizaje":           MISION_OBSTACULOS,

    "avanzar_hacia_aruco":  MISION_AVANZAR_HACIA_ARUCO,
    "cajas_lateral": MISION_CAJAS_LATERAL,          # <-- NUEVO

    "rutina_expo": MISION_RUTINA_EXPO,
}

# *************************************************************************************
# --- Secuencia personalizada (tecla 0) ---
# *************************************************************************************




# ───────────────────────────────────────────────────────────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
# ─── TECLAS (lo que tocas al añadir misiones nuevas) ─────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
# ───────────────────────────────────────────────────────────────────────────────────────────────
TECLAS_MISION = {
    ord('3'): "solo_vuelo",
    ord('9'): "manual",
    ord('0'): "secuencia",

    
    ord('u'): "aruco_alinear",
    ord('l'): "aruco_aterrizar",                   # en TECLAS_MISION

    ord('w'): "ventanas",
    ord('r'): "barras",
    ord('j'): "barras_verde",
    ord('k'): "barras_azul",
    ord('m'): "test_altura",
    ord('y'): "cajas_lateral",
    
    #ord('g'): "cajas_barrido",
    

    ord('6'): "cajas_aruco",  # 
    
    ord('p'): "cuarto_oscuro", # cuarto oscuro solo
    ord('o'): "cuarto_aterrizaje",    #cuarto oscuro con aterrizaje
    ord('n'): "cajas_navegadas", # llegar a la caja 


    ord('4'): "cajas",
    ord('5'): "aruco_solo",  # solo centrar aruco
    ord('t'): "avanzar_hacia_aruco",  # avanzar hacia el aruco de aterrizaje
    ord('e'): "rutina_expo",

    #ord('i'): (None, Estado.TEST_GIMBAL_POSES, "Test gimbal poses", None),
}

TECLAS_TEST = {
    ord('2'): (None,    Estado.TEST_GIMBAL,     "Test de gimbal",    None),
    ord('7'): ("caja",  Estado.TEST_CAJAS,      "Probando cajas",    "abajo"),
    ord('8'): ("aruco", Estado.TEST_ARUCO,      "Probando ArUco",    "abajo"),
    ord('v'): ("ventana", Estado.TEST_VENTANA,  "Probando ventana",  "frente"),
    ord('b'): ("barras",  Estado.TEST_BARRAS,   "Probando barras",   "frente"),
    ord('i'): ("bebes", Estado.TEST_BEBES, "Probando bebes",
               (GIMBAL_BEBES_PITCH, GIMBAL_BEBES_YAW)),
}


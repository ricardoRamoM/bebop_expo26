#!/usr/bin/env python3
# ATENCIoN: este archivo ejecuta misiones; los datos de las misiones estan
# en misiones_3_expo.py. Si vas a cambiar velocidades, tiempos, ganancias, orden de
# fases o combinaciones, NO edites aqui: edita mision_imav_3_expo.py.

"""
mision_imav_3_expo.py - Maquina de estados de misiones IMAV 2026.
Las misiones ahora son listas de Pasos; el motor decide el orden.

Dependencias: control_dron.py, percepcion.py, djiInterface.py, mision_imav_3_expo.py,
              interfaz_3_expo.py (video + HUD + conexion).

=============================================================================
LECCION MAS IMPORTANTE (validada en vuelo):
El virtual stick NO se puede habilitar mientras el auto-takeoff de DJI
sigue en curso. Si se habilita antes de tiempo, la app responde
'Received: enableVirtualStick' igualmente (eso solo acusa el HTTP, no el
exito) pero el modo nunca se activa y el dron ignora todos los sticks:
despega y se queda fijo. Por eso T_DESPEGUE = 10 s y por eso se rehabilita
el virtual stick al entrar en cada fase con movimiento. NO BAJAR ESE TIEMPO.
=============================================================================

Misiones desde IDLE:
    3 solo-vuelo   4 cajas   5 ArUco   6 cajas+ArUco
    w ventana      r barras rojo   j barras verde   k barras azul
    u ArUco alinear        n multi-cajas (3 cajas)    m test altura ArUco
    9 manual (teclado)     0 secuencia personalizada
Pruebas en tierra (no mueven el dron; el gimbal si se orienta):
    1 camara   2 gimbal
    7 cajas [gimbal abajo]    8 ArUco   [gimbal abajo]
    v ventana [gimbal frente] b barras [gimbal frente]
    c multi-cajas [gimbal -45º] - solo detección, no mueve el dron
    
    Emergencia (cualquier estado):
    ESC     -> MANUAL; el piloto toma el control con wasd r/f z/c
    ESPACIO -> aterrizaje de emergencia inmediato
    q       -> salir (solo con el dron en tierra)
    h       -> oculta/muestra el HUD (lo intercepta main, no llega a la FSM)

"""

# =============================================================================
# ARQUITECTURA: CUATRO ARCHIVOS, CUATRO RESPONSABILIDADES
# =============================================================================
#
#   misiones_3_expo.py     QUe se hace. Datos puros: estados, constantes de vuelo,
#                     y las misiones como listas de Pasos. No importa nada
#                     de este archivo. No tiene logica.
#
#   percepcion.py     CoMO se ve el mundo. Detectores + despacho. No sabe de
#                     FSM ni de vuelo.
#
#   interfaz_3_expo.py     CoMO se conecta el sistema con el exterior: conexion
#                     WildBridge, captura de video, HUD. No sabe de misiones.
#
#   mision_imav_3_expo.py  CoMO se ejecuta. La FSM, el tick, y un handler por
#                     Estado. Cada handler dice "termine" o "falle"; el motor
#                     (_avanzar_paso) decide que paso viene despues.
#
# PARA AFINAR ALGO DE UNA MISIoN: solo misiones_3_expo.py.
# PARA AÑADIR UN TIPO DE FASE NUEVA: enum en misiones_3_expo.py, un _h_* aqui,
#   registrar en self._handlers.
# PARA CAMBIAR EL HUD O EL PIPELINE DE VIDEO: interfaz_3_expo.py.
# PARA CAMBIAR UN DETECTOR O AFINAR UN UMBRAL DE VISIoN: percepcion.py.
#
# LO QUE LOS HANDLERS NO DEBEN HACER NUNCA
#
#   - Llamar a self.cambiar(Estado.OTRO_PASO_DE_LA_MISION, ...) para
#     encadenar pasos. Se usa self._avanzar_paso() y el motor decide.
#   - Saltar directamente a ATERRIZAJE en una mision normal. Para eso esta
#     _avanzar_paso() al final de la lista.
#   - Consultar self.mision_nombre para ramificar. Si dos misiones necesitan
#     el mismo estado con numeros distintos, la solucion es params={...} en
#     el Paso, no un if en el handler.
#
# El flujo normal de una mision son pasos encadenados por _avanzar_paso().
# Las condiciones de fallo dentro de un mismo paso (p.ej. "perdi la caja
# durante el descenso") NO son estados nuevos: se resuelven con sub-fases
# internas del handler (_fase_cajas = "recuperar"/"retroceder"). 
# =============================================================================
import math
import sys
import time
import cv2

from bebop_ros import (
    Dron,
    BATERIA_CRITICA,
    V_OBJETIVO_DEFECTO,
    normaliza_angulo,
)

# ---- Datos de mision y constantes de vuelo ----
import misiones_3_expo as M
from misiones_3_expo import (
    Estado, MISIONES, TECLAS_MISION,
    ESTADOS_TEST, TECLAS_TEST
)

# ---- Percepcion (detectores + despacho) ----
from percepcion import DetectorAruco, DetectorBebes, ejecutar_deteccion

# ---- Interfaz (conexion, video, HUD) ----
import interfaz_3_expo as V

from collections import deque

# ==================== MAQUINA DE ESTADOS ====================


class MaquinaEstados:

    def __init__(self, dron):
        self.dron = dron
        self.aruco = DetectorAruco(target_id=M.ARUCO_ID,
                                   marker_size=M.ARUCO_TAMANOS_M[M.ARUCO_ID])
        self.bebes = DetectorBebes()

        self.estado = Estado.IDLE
        self.mision_nombre = "ninguna"
        self.t_estado = time.time()
        self.mensaje = "Esperando instrucciones"

        # Estado de mision
        self._pasos = []
        self._paso_idx = 0

        # Estado por paso (se reinicia en cambiar())
        self.frames_centrado = 0
        self._paso_iniciado = False
        self._sticks_fase = False

        # Deteccion
        self.detector = None
        self.ultimo_data = None
        self.salir = False
        self._avisos = set()



        # Parametros por-test (p.ej. multi-caja con overrides del detector)
        self._test_params = {}
        # Ultimos candidatos vistos por el detector multi-caja (para
        # inspeccion externa: logging, calibracion, replays).
        self._candidatos_actuales = []

        # --- Multi-cajas: tracker de IDs estables ---
        self._tracked_boxes = []       # lista de dicts {id, cx, cy, area, ...}
        self._next_track_id = 0
        self._visited_ids = set()      # IDs ya visitados (para no repetir)
        self._fase_multi = "subir"     # sub-fase interna del handler
        self._cajas_visitadas = 0
        self._caja_actual_id = None
        self._gimbal_actual = 0.0
        self._frames_multi_detectado = 0


        # Manual
        self._manual_dir = {}
        self._manual_hasta = 0.0
        self._manual_terminar = False

        # Secuencia personalizada (tecla 0)
        self._paso_secuencia = 0
        self._sec_paso_inicializado = False
        self._secuencia_actual      = []      # <-- NUEVO

        # Ventana (mision VENTANA_SOLO)
        # Sub-fases: "gimbal" | "buscar" | "centrar" | "esperar".
        self._fase_ventana = "gimbal"
        self._frames_ventana_detectado = 0

        # Barras (mision BARRAS_SOLO)
        # Sub-fases: "gimbal" | "buscar" | "centrar" | "esperar".
        self._fase_barras = "gimbal"
        self._frames_barras_detectado = 0

        # ArUco (mision 5, estado ARUCO_SOLO)
        # Sub-fases: "subir" | "gimbal" | "buscar" | "centrar".
        self._fase_aruco = "subir"
        self._frames_aruco_detectado = 0



        # ArUco alinear (mision ARUCO_ALINEAR)
        # Sub-fases: "subir" | "gimbal" | "buscar" | "centrar" |
        #            "alinear" | "esperar".
        self._fase_aruco_alinear = "subir"
        self._frames_aruco_alinear_detectado = 0
        self._ultimo_stick_giro = 0.0
        self._t_ultimo_aruco_alinear = 0.0
        self._yaw_aruco_iniciado = False


        # ArUco aterrizar (mision ARUCO_ATERRIZAR, tecla l)
        # Sub-fases: subir | gimbal_inicial | buscar | acercar
        #            | descender | recuperar
        self._fase_aa = "subir"
        self._aa_gimbal = 0.0
        self._aa_t_gimbal_cmd = 0.0
        self._aa_t_visto = 0.0
        self._aa_z_ultimo = float("inf")
        self._aa_frames_det = 0
        self._aa_t_inicio = 0.0


        # Cajas (misiones 4 y 6, estado CAJAS_SOLO)
        # Sub-fases: "subir" -> "gimbal" -> "buscar" -> "centrar" -> "descender"
        #            -> "esperar" -> "subir_vuelta" -> "retroceder"
        # Ramas de fallo: "centrar"/"descender" pierden la caja -> "recuperar";
        #            "recuperar" agota su tiempo -> "retroceder".
        self._fase_cajas = "subir"
        self._frames_caja_detectado = 0
        self._descenso_acum = 0.0
        self._t_prev_descenso = time.time()

        # Cajas barrido (mision CAJAS_BARRIDO, tecla g)
        # Sub-fases: subir | gimbal | barrer | centrar | recuperar
        #            | descender | termico | subir_vuelta
        self._fase_barr = "subir"
        self._cajas_visitadas_barr = 0
        # Indices del plan de barrido
        self._barr_bloque_idx = 0
        self._barr_impulso_idx = 0
        self._barr_estado_impulso = "avanzando"   # "avanzando" | "pausa"
        self._barr_t_impulso_inicio = 0.0
        self._barr_frames_det = 0
        # Ciclo de visita
        self._frames_caja_barr = 0
        self._descenso_barr_acum = 0.0
        self._t_prev_descenso_barr = time.time()
        self._baja_completada_barr = False
        self._barr_skip_det = 0
        # Despegue / aterrizaje
        self._despegue_enviado = False
        self._t_ultimo_land = 0.0

        self._fase_altura = "gimbal"
        self._buffer_z = deque(maxlen=M.ALTURA_ARUCO_MUESTRAS)
        self._h_antes = 0.0

        # Giro test (tecla y)
        self._fase_giro_test = "girar"    # "girar" | "hover"

        self._aterrizaje_land_enviado = False
        self._aterrizaje_t_land = 0.0

        # Recuerda desde dónde se entró a un test, para volver ahí al salir con 'x'
        self._estado_antes_test = Estado.IDLE

        # Despacho estado -> handler. Lo que no este aqui no hace nada.
        self._handlers = {
            Estado.IDLE:             self._h_idle,
            Estado.DESPEGUE:         self._h_despegue,
            Estado.ATERRIZAJE:       self._h_aterrizaje,
            Estado.CONTROL_PILOTO:   self._h_control_piloto,

            Estado.TEST_GIMBAL:      self._h_test_gimbal,
            Estado.TEST_CAJAS:       self._h_test_vision,
            Estado.TEST_ARUCO:       self._h_test_vision,

            Estado.ARUCO_ATERRIZAR:  self._h_aruco_aterrizar,   # <-- nuevo
            Estado.TEST_VENTANA:     self._h_test_vision,
            Estado.TEST_BARRAS:      self._h_test_vision,

            Estado.MULTI_CAJAS_SOLO: self._h_multi_cajas_solo,   # <-- nuevo

            Estado.SOLO_VUELO:       self._h_solo_vuelo,

            Estado.MANUAL:           self._h_manual,
            Estado.SECUENCIA:        self._h_secuencia,
            Estado.ARUCO_SOLO:       self._h_aruco_solo,
            Estado.ARUCO_ALINEAR:    self._h_aruco_alinear,   # <-- nuevo
            Estado.CAJAS_SOLO:       self._h_cajas_solo,
            Estado.CAJAS_BARRIDO:    self._h_cajas_barrido,  # <-- nuevo
            
            Estado.BARRAS_SOLO:      self._h_barras_solo,    # <-- nuevo

            Estado.GIRO_TEST:        self._h_giro_test,     # <-- nuevo
            Estado.VOLVER_YAW:       self._h_volver_yaw,

            Estado.TEST_ALTURA_ARUCO: self._h_test_altura_aruco,

            Estado.IR_A_CAJAS:    self._h_ir_a_cajas,
            Estado.SALIR_CAJAS:   self._h_salir_cajas,
            Estado.AVANZAR_ARUCO: self._h_avanzar_aruco,
            Estado.AVANZAR_HACIA_ARUCO: self._h_avanzar_hacia_aruco,
            Estado.MOVIMIENTO_CUARTO_OSCURO: self._h_movimiento_cuarto_oscuro,
            Estado.OBSTACULOS_SOLO: self._h_obstaculos_solo,   # <-- AÑADIR ESTA LÍNEA
            Estado.ARUCO_CENTRAR: self._h_aruco_centrar,
            Estado.ESPERAR: self._h_esperar,

            Estado.TEST_GIMBAL_POSES: self._h_test_gimbal_poses,
            Estado.TEST_BEBES:       self._h_test_vision,
            Estado.CAJAS_LATERAL:    self._h_cajas_lateral,   # <-- NUEVO

            Estado.VENTANA_SOLO:     self._h_ventana_solo,   # <-- nuevo
            Estado.GIRAR_GRADOS:     self._h_girar_grados,   # <-- NUEVO
        }

    # ---------- utilidades ----------

    def cambiar(self, nuevo, mensaje=""):
        print(f"[FSM] {self.estado.name} -> {nuevo.name}"
              f"{'  (' + mensaje + ')' if mensaje else ''}")
        self.estado = nuevo
        self.t_estado = time.time()
        self.frames_centrado = 0
        self._sticks_fase = False
        self._paso_iniciado = False
        # Limpiar pulso manual al cambiar de estado: cualquier movimiento
        # en curso pertenece al estado que dejamos atrás. Sin esto, entrar
        # a un test desde manual o salir con 'x' dejaría un pulso residual
        # que se aplicaría al volver a MANUAL.
        self._manual_dir = {}
        self._manual_hasta = 0.0
        self._manual_terminar = False
        if mensaje:
            self.mensaje = mensaje
        if nuevo == Estado.ATERRIZAJE:
            self._aterrizaje_land_enviado = False
            self._aterrizaje_t_land = 0.0

    @property
    def transcurrido(self):
        return time.time() - self.t_estado

    @property
    def paso_actual(self):
        if 0 <= self._paso_idx < len(self._pasos):
            return self._pasos[self._paso_idx]
        return None

    def sticks_de_fase(self):
        if not self._sticks_fase:
            self._sticks_fase = True
            self.dron.habilitar_sticks()

    def abortar(self, motivo):
        if self.estado == Estado.ATERRIZAJE:
            return
        if not self.dron.puede_estar_volando:
            return
        self.dron.aterrizaje_emergencia()
        self.detector = None
        self.cambiar(Estado.ATERRIZAJE, f"ABORT: {motivo}")

    def aviso(self, texto):
        if texto not in self._avisos:
            self._avisos.add(texto)
            print(f"[AVISO] {texto}")

    # ---------- motor de misiones ----------

    def _entrar_paso_actual(self, motivo=""):
        """Coloca la FSM en el estado del paso actual."""
        paso = self.paso_actual
        if paso is None:
            self.cambiar(Estado.ATERRIZAJE, motivo or "Mision completa")
            return
        n = f"{self._paso_idx + 1}/{len(self._pasos)}"
        sufijo = f" - {motivo}" if motivo else ""
        self.cambiar(paso.estado, f"Paso {n}{sufijo}")

    def _avanzar_paso(self, motivo=""):
        """Siguiente paso. Si no hay mas, va a ATERRIZAJE."""
        self._paso_idx += 1
        self._entrar_paso_actual(motivo)

    def iniciar_mision(self, nombre):
        if nombre not in MISIONES:
            self.mensaje = f"Mision desconocida: {nombre}"
            return
        ok, problemas = self.dron.preflight()
        if not ok:
            self.mensaje = f"Preflight: {problemas[0]}"
            return
        self.mision_nombre = nombre
        self._pasos = list(MISIONES[nombre])
        self._paso_idx = 0
        self._despegue_enviado = False
        self._paso_secuencia = 0
        self._sec_paso_inicializado = False
        self._manual_dir = {}
        self._manual_hasta = 0.0
        self._manual_terminar = False
        print(f"\n*** EL DRON VA A DESPEGAR - {nombre} ***\n")
        self.cambiar(Estado.DESPEGUE, nombre)

    # *******************************************************************************************
    # ---------- teclado ----------
    # *******************************************************************************************

    def entrar_test_vision(self, key):
        # Recordar de dónde venimos para volver ahí al salir con 'x'
        self._estado_antes_test = self.estado
        # Si venimos de MANUAL, cortar cualquier pulso pendiente:
        # de lo contrario, al volver del test el dron reanudaría
        # el último movimiento manual durante T_PULSO_MANUAL.
        if self.estado == Estado.MANUAL:
            self._manual_dir = {}
            self._manual_hasta = 0.0
            self._manual_terminar = False

        detector, estado, etiqueta, gimbal = TECLAS_TEST[key]
        self.detector = detector
        self._test_params = {}                       # <-- CAMBIO
        self._candidatos_actuales = []               # <-- CAMBIO

        
        # Gimbal: tupla (pitch, yaw) o string/número
        if isinstance(gimbal, tuple):           # (pitch, yaw)
            self.dron.gimbal_pitch(float(gimbal[0]))
            self.dron.gimbal_yaw(float(gimbal[1]))
        else:
            self.dron.gimbal_centrar_yaw()      # por si venías del test de bebés
            if gimbal == "abajo":
                self.dron.gimbal_abajo()
            elif gimbal == "frente":
                self.dron.gimbal_frente()
            elif gimbal is not None:
                self.dron.gimbal_pitch(float(gimbal))

        # Bebés: arranca la ventana temporal y pasa el detector por params
        if estado == Estado.TEST_BEBES:
            self.bebes.reiniciar()
            self._test_params = {"detector_bebes": self.bebes}

        # ArUco: fija el target al de aterrizaje
        if detector == "aruco":
            self.aruco.set_target_id(
                M.ARUCO_ID,      #ARUCO_ID_ATERRIZAJE  #ARUCO_ID_EXPO
                M.ARUCO_TAMANOS_M[M.ARUCO_ID])
            self.aruco.reiniciar_tracking()

        

        self.cambiar(estado, etiqueta)

    def procesar_tecla(self, key):
        # --- EMERGENCIA: funciona en CUALQUIER estado ---
        if key == ord(' '):
            self.dron.aterrizaje_emergencia()
            self.detector = None
            self.cambiar(Estado.ATERRIZAJE, "ATERRIZAJE DE EMERGENCIA (ESPACIO)")
            return
        #27 es ESC
        if key == 27:  # ESC -> MANUAL
            # ESC toma el control manual: wasd r/f z/c, t/g gimbal, x aterrizar.
            #
            # Excepciones por seguridad:
            # - ATERRIZAJE: no interrumpimos el descenso. Ya está bajando
            #   (fase lenta por cmd_vel o ya con land publicado); salir a
            #   MANUAL a media bajada podría dejar el dron colgado a pocos
            #   centímetros del suelo o ignorar el comando de aterrizaje.
            # - FIN + dron en tierra: no hay nada que controlar.
            # - IDLE + dron en tierra: ídem, primero hay que despegar.
            if self.estado in (Estado.FIN, Estado.IDLE) and \
            not self.dron.puede_estar_volando:
                return
            self.dron.detener()
            self.detector = None
            # ESC aborta la misión en curso. Si no limpiásemos _pasos, pulsar
            # 'x' dentro de MANUAL avanzaría al SIGUIENTE paso de la misión
            # original y el dron se iría a hacer cosas raras desde el sitio
            # donde esté. Con _pasos = [], 'x' en MANUAL va a ATERRIZAJE.
            self._pasos = []
            self._paso_idx = 0
            self.cambiar(Estado.MANUAL,
                        "MANUAL - wasd r/f z/c mover | x aterrizar")
            return
        
        if key == ord('q') and not self.dron.puede_estar_volando:
            self.salir = True
            return

        # Pilotaje con teclado (solo en MANUAL) + tests de vision
        if self.estado == Estado.MANUAL:
            if key in TECLAS_TEST:
                self.entrar_test_vision(key)
                return

            direcciones = {
                ord('w'): {"adelante": M.V_MANUAL_AVANCE},
                ord('s'): {"adelante": -M.V_MANUAL_AVANCE},
                ord('a'): {"derecha": -M.V_MANUAL_LATERAL},
                ord('d'): {"derecha": M.V_MANUAL_LATERAL},
                ord('r'): {"arriba": M.V_MANUAL_VERTICAL},
                ord('f'): {"arriba": -M.V_MANUAL_VERTICAL},
                ord('z'): {"giro": -M.V_MANUAL_GIRO},
                ord('c'): {"giro": M.V_MANUAL_GIRO},
            }
            if key in direcciones:
                self._manual_dir = direcciones[key]
                self._manual_hasta = time.time() + M.T_PULSO_MANUAL
            elif key == ord('t'):
                self.dron.gimbal_abajo()
            elif key == ord('g'):
                self.dron.gimbal_frente()
            elif key == ord('x'):
                self._manual_dir = {}
                self._manual_terminar = True

        elif self.estado in ESTADOS_TEST:
            if key in TECLAS_TEST:              # cambio a OTRO test
                self.entrar_test_vision(key)
            elif key == ord('x'):               # salir del test
                self.detector = None
                self.dron.gimbal_frente()
                destino = self._estado_antes_test
                if destino not in (Estado.IDLE, Estado.MANUAL):
                    destino = Estado.IDLE
                self._estado_antes_test = Estado.IDLE
                self.cambiar(destino, "Prueba de vision terminada")
            else:
                direcciones = {
                    ord('w'): {"adelante": M.V_MANUAL_AVANCE},
                    ord('s'): {"adelante": -M.V_MANUAL_AVANCE},
                    ord('a'): {"derecha": -M.V_MANUAL_LATERAL},
                    ord('d'): {"derecha": M.V_MANUAL_LATERAL},
                    ord('r'): {"arriba": M.V_MANUAL_VERTICAL},
                    ord('f'): {"arriba": -M.V_MANUAL_VERTICAL},
                    ord('z'): {"giro": -M.V_MANUAL_GIRO},
                    ord('c'): {"giro": M.V_MANUAL_GIRO},  
                }
                if key in direcciones:
                    self._manual_dir = direcciones[key]
                    self._manual_hasta = time.time() + M.T_PULSO_MANUAL
                elif key == ord('t'):
                    self.dron.gimbal_abajo()
                elif key == ord('g'):
                    self.dron.gimbal_frente()


        elif self.estado == Estado.IDLE:        # ← "estoy en reposo"
            if key in TECLAS_TEST:              # ENTRADA a un test desde cero
                self.entrar_test_vision(key)    
            elif key in TECLAS_MISION:          # o arranco una misión
                self.iniciar_mision(TECLAS_MISION[key])

    # ---------- vigilancia ----------

    def vigilar(self):
        if not self.dron.puede_estar_volando:
            return

        e = self.dron.estado()

        if self.estado == Estado.CONTROL_PILOTO:
            if not e["override"]:
                self.cambiar(Estado.SOLO_VUELO,
                             "Piloto libero el control - estacionario")
            return

        if e["override"] and self.estado not in (Estado.ATERRIZAJE,
                                                Estado.FIN,
                                                Estado.MANUAL):
            self.aviso("override manual detectado: el piloto tiene el control")
            self.detector = None
            self.cambiar(Estado.CONTROL_PILOTO, "PILOTO EN CONTROL")
            return

        if self.estado in (Estado.ATERRIZAJE, Estado.FIN):
            return

        if 0 <= e["bateria"] < BATERIA_CRITICA:
            self.abortar(f"bateria critica {e['bateria']}%")
            return

    # ---------- control de centrado ----------

    def centrado(self, data):
        ex, ey = data["error_x"], data["error_y"]
        if abs(ex) < M.DEADBAND_PX and abs(ey) < M.DEADBAND_PX:
            return 0.0, 0.0, True

        def p(err):
            out = M.KP_CENTRADO * err
            return max(-M.SALIDA_MAX_CENTRADO, min(M.SALIDA_MAX_CENTRADO, out))

        return p(-ey), p(ex), False


    def _aplicar_pulso_manual(self):
        """Aplica el pulso manual si sigue vigente. Solo sticks; no toca
        estado, mensaje ni detector. Devuelve True si aplicó algo.

        Reutilizado por _h_manual() y por tick() en ESTADOS_TEST (para
        pilotar mientras corre un test de visión).
        """
        if self._manual_dir and time.time() < self._manual_hasta:
            self.dron.mover(**self._manual_dir)
            return True
        return False


    # ================================================================
    # HELPER — centrado especifico del barrido
    # ================================================================

    def centrado_barr(self, data):
        """Centrado para el barrido. Usa constantes especificas (mas
        suaves y con deadband mas ancho) porque la caja vista desde
        el barrido es mas pequena y el detector mas ruidoso. Devuelve
        (adelante, derecha, ok) igual que self.centrado().
        """
        ex, ey = data["error_x"], data["error_y"]
        if abs(ex) < M.BARRIDO_DEADBAND_PX and abs(ey) < M.BARRIDO_DEADBAND_PX:
            return 0.0, 0.0, True

        def p(err):
            out = M.BARRIDO_KP_CENTRADO * err
            return max(-M.BARRIDO_SALIDA_MAX_CENTRADO,
                       min(M.BARRIDO_SALIDA_MAX_CENTRADO, out))

        return p(-ey), p(ex), False

    def confirmar_centrado_barr(self, ok):
        """Confirmacion de centrado con umbral propio del barrido."""
        if ok:
            self.frames_centrado += 1
            return self.frames_centrado >= M.BARRIDO_FRAMES_CENTRADO_OK
        self.frames_centrado = 0
        return False

    def confirmar_centrado(self, ok):
        if ok:
            self.frames_centrado += 1
            return self.frames_centrado >= M.FRAMES_CENTRADO_OK
        self.frames_centrado = 0
        return False


    def centrado_frente(self, data, offset_y_px=0.0):
        """
        Centrado con gimbal AL FRENTE.

        A diferencia del centrado con gimbal abajo (donde error_y es
        AVANCE), aqui error_y es ALTURA: el eje Y de la imagen sube/baja.
        Por eso devuelve (derecha, arriba, ok) en vez de
        (adelante, derecha, ok).

        offset_y_px > 0 desplaza el objetivo hacia ARRIBA en la imagen:
        el dron tendra que subir mas para que el punto centrado caiga
        sobre (cx, cy - offset). Se usa en barras para pasar por encima
        o por debajo segun el color.
        """
        ex = data["error_x"]
        ey = data["error_y"] - offset_y_px
        if abs(ex) < M.DEADBAND_PX and abs(ey) < M.DEADBAND_PX:
            return 0.0, 0.0, True

        def p(err):
            out = M.KP_CENTRADO * err
            return max(-M.SALIDA_MAX_CENTRADO, min(M.SALIDA_MAX_CENTRADO, out))

        return p(ex), p(-ey), False

    def centrado_barras(self, data):
        """
        Centrado con gimbal AL FRENTE para barras.

        error_x -> lateral (como siempre).
        Vertical: no se corrige por error_y sino por 'ajuste_px', que ya
        calcula barras.py como "cuantos pixeles subir/bajar para librar la
        barra con MARGEN_BARRA_PX de holgura". El signo viene resuelto del
        detector (positivo = subir, negativo = bajar).
        """
        ex = data["error_x"]
        ay = data["ajuste_px"]
        ok = (abs(ex) < M.DEADBAND_PX and abs(ay) < M.DEADBAND_PX)
        if ok:
            return 0.0, 0.0, True

        def p(err):
            out = M.KP_CENTRADO * err
            return max(-M.SALIDA_MAX_CENTRADO, min(M.SALIDA_MAX_CENTRADO, out))

        return p(ex), p(ay), False
        
    # ==================================================================================
    # TICK
    # ==================================================================================

    def tick(self, frame, frame_completo=None):
        dron = self.dron
        dron.actualizar_estimaciones()
        self.vigilar()

        # Params del paso actual (p.ej. colores de barras). Solo se usan
        # cuando el paso es de BARRAS_SOLO; para el resto, vacio.
        # Los tests de vision que lo necesiten (multi-caja) los pasan por
        # self._test_params.                             # <-- CAMBIO
        params = {}
        if self.estado in (Estado.BARRAS_SOLO,
                           Estado.MULTI_CAJAS_SOLO,
                           Estado.OBSTACULOS_SOLO,
                           Estado.VENTANA_SOLO) and self.paso_actual:
            params = self.paso_actual.params
        elif self.estado == Estado.TEST_BEBES:
            params = self._test_params
        elif self.estado == Estado.MOVIMIENTO_CUARTO_OSCURO and self.paso_actual:
            # <-- NUEVO: cuarto oscuro con deteccion de bebes opcional
            params = dict(self.paso_actual.params)
            if params.get("detectar_bebes"):
                params["detector_bebes"] = self.bebes


        anotado, data = ejecutar_deteccion(self.detector, frame,
                                           frame_completo, self.aruco,
                                           params)
        self.ultimo_data = data

        handler = self._handlers.get(self.estado)
        if handler:
            # Overlay manual: permite pilotar con wasd/rf/z durante un test.
            # Se aplica ANTES del handler. Los handlers de test no tocan
            # sticks (solo leen data y mueven gimbal), así que no se pisan.
            if self.estado in ESTADOS_TEST:
                self._aplicar_pulso_manual()
            handler(data)

        return anotado

    # ==================================================================================
    # HANDLERS — un metodo por estado.
    # Regla: NUNCA dicen "ahora ve a X". Solo dicen "termine" o "falle".
    # ==================================================================================

    # ****************************************************************************************
    # HANDLERS — FRAMEWORK (IDLE, despegue, aterrizaje, abort, override, VOLVER_YAW)
    # ****************************************************************************************

    def _h_idle(self, data):
        self.detector = None
        self.mision_nombre = "ninguna"
        self.mensaje = "IDLE - elige prueba o mision con el teclado"

    def _h_despegue(self, data):
        dron = self.dron
        if not self._despegue_enviado:
            self._despegue_enviado = True
            dron.despegar()

        self.mensaje = (f"Despegando... {self.transcurrido:.1f}/"
                        f"{M.T_DESPEGUE}s  h~{dron.altura_estimada():.2f}m")

        if self.transcurrido >= M.T_DESPEGUE:
            dron.marcar_en_vuelo()
            dron.habilitar_sticks()
            self._paso_idx = 0
            self._entrar_paso_actual("En el aire")

    def _h_aterrizaje(self, data):
        dron = self.dron

        # --- Fase 1: descenso lento por cmd_vel ---
        if not self._aterrizaje_land_enviado:
            h = dron.altura_estimada()
            if (h > M.ALTURA_ATERRIZAJE_LENTO_M
                    and self.transcurrido < M.T_ATERRIZAJE_LENTO_MAX):
                dron.descender_lento(v=-M.V_ATERRIZAJE_LENTO)
                self.mensaje = (f"Descenso lento {h:.2f} -> "
                                f"{M.ALTURA_ATERRIZAJE_LENTO_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_ATERRIZAJE_LENTO_MAX:.0f}s")
                return
            # Llegamos al umbral (o timeout): soltamos land
            dron.detener()
            dron.aterrizar()
            self._aterrizaje_land_enviado = True
            self._aterrizaje_t_land = time.time()
            self.mensaje = "Land enviado (a baja altura)"
            return

        # --- Fase 2: esperar a que el firmware confirme ---
        t_desde_land = time.time() - self._aterrizaje_t_land
        vh = dron.velocidad_horizontal()
        vv = abs(dron.velocidad_vertical())
        quieto = vh < M.UMBRAL_QUIETO and vv < M.UMBRAL_QUIETO
        self.mensaje = (f"Aterrizando {t_desde_land:.1f}s  "
                        f"v={vh:.2f} vz={vv:.2f}")

        if t_desde_land >= M.T_ATERRIZAJE_FINAL and quieto:
            dron.marcar_aterrizado()
            self.detector = None
            self.cambiar(Estado.FIN, "Mision completada")
        elif t_desde_land > M.T_ATERRIZAJE_FINAL + 5.0:
            self.aviso("TIMEOUT post-land; revisar dron MANUALMENTE")
            dron.marcar_aterrizado()
            self.detector = None
            self.cambiar(Estado.FIN, "Mision completada (con aviso)")
    
    def _h_control_piloto(self, data):
        self.mensaje = ("PILOTO EN CONTROL - mision cancelada. "
                        "En Hover. ESPACIO para aterrizar.")

    def _h_volver_yaw(self, data):
        """Gira hasta recuperar el heading que tenia el dron al despegar.

        No centra nada, no usa camara: solo cierra el lazo de yaw por brujula.
        Termina por tolerancia o por timeout (compas perturbado en interior).
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            if not dron.volver_a_yaw_despegue():
                self._avanzar_paso("Sin yaw de despegue; saltando")
                return

        terminado, err = dron.paso_giro()
        self.mensaje = (f"Volviendo al yaw de despegue  err={err:+.1f} deg  "
                        f"{self.transcurrido:.1f}/"
                        f"{M.T_GIRO_DESPEGUE_MAX:.1f}s")

        if terminado:
            dron.detener()
            self._avanzar_paso("Yaw de despegue recuperado")
        elif self.transcurrido > M.T_GIRO_DESPEGUE_MAX:
            dron.detener()
            self.aviso(f"giro a yaw de despegue no cerro en "
                    f"{M.T_GIRO_DESPEGUE_MAX:.0f}s (err={err:+.1f} deg) - "
                    f"posible perturbacion magnetica en interior")
            self._avanzar_paso("Yaw de despegue: timeout")

    def _h_giro_test(self, data):
        """Test de VOLVER_YAW: gira a stick constante T_GIRO_TEST_S y luego
        se queda en hover otro T_GIRO_TEST_S antes de devolver el control al
        motor (que pasara al siguiente paso, tipicamente VOLVER_YAW).

        Sub-fases internas: "girar" -> "hover" -> _avanzar_paso().

        No lee vision ni cierra lazo: solo sticks + reloj. Todo lo que
        necesita lo tiene ya en misiones_3_expo.py (T_GIRO_TEST_S, V_GIRO_TEST).
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_giro_test = "girar"

        # --- Sub-fase: girar ---
        if self._fase_giro_test == "girar":
            dron.mover(giro=M.V_GIRO_TEST)
            self.mensaje = (f"Girando (test) "
                            f"{self.transcurrido:.1f}/{M.T_GIRO_TEST_S:.1f}s")
            if self.transcurrido >= M.T_GIRO_TEST_S:
                dron.detener()
                self._fase_giro_test = "hover"
                self.t_estado = time.time()
                self.mensaje = "Hover antes de volver al yaw..."

        # --- Sub-fase: hover (quieto, reloj corriendo) ---
        elif self._fase_giro_test == "hover":
            dron.detener()
            self.mensaje = (f"Hover (test) "
                            f"{self.transcurrido:.1f}/{M.T_GIRO_TEST_S:.1f}s")
            if self.transcurrido >= M.T_GIRO_TEST_S:
                self._avanzar_paso("Giro + hover completados")

    def _h_girar_grados(self, data):
        """Gira un angulo relativo (positivo = derecha / horario) y suelta.

        Sub-fases: "girar" -> _avanzar_paso() (o salida por timeout).

        Cierra el lazo con la brujula igual que _h_aruco_alinear / _h_salir_cajas:
        iniciar_giro() fija el delta en grados y paso_giro() devuelve
        (terminado, err_actual). La brujula es lo que realmente cierra
        el giro; la vision no interviene.

        Si el compas esta perturbado en interior y no llega en timeout,
        suelta sticks, deja un [AVISO] y sigue (no aborta la mision):
        en una secuencia larga es mejor seguir que quedarse girando.

        params:
            grados:  grados a girar (positivo = derecha, negativo = izquierda).
                    Default: M.GIRAR_GRADOS_DEFAULT (90).
            timeout: s maximos (default M.GIRAR_GRADOS_TIMEOUT).
        """
        self.sticks_de_fase()
        dron = self.dron

        params = self.paso_actual.params if self.paso_actual else {}
        grados  = float(params.get("grados",  M.GIRAR_GRADOS_DEFAULT))
        timeout = float(params.get("timeout", M.GIRAR_GRADOS_TIMEOUT))

        # --- Entrada: fija el heading objetivo UNA sola vez ---
        if not self._paso_iniciado:
            self._paso_iniciado = True
            dron.iniciar_giro(grados)
            print(f"[GIRAR_GRADOS] iniciar_giro({grados:+.1f})  "
                f"heading_actual={dron.heading():+.1f}")

        # --- Sub-fase unica: cerrar el giro con brujula ---
        terminado, err = dron.paso_giro()
        self.mensaje = (f"Girando {grados:+.0f} deg  err={err:+.1f}  "
                        f"{self.transcurrido:.1f}/{timeout:.1f}s")

        if terminado:
            dron.detener()
            self._avanzar_paso(f"Giro {grados:+.0f} completado")
        elif self.transcurrido > timeout:
            dron.detener()
            self.aviso(f"giro {grados:+.0f} no cerro en {timeout:.1f}s "
                    f"(err={err:+.1f}) - posible perturbacion magnetica")
            self._avanzar_paso(f"Giro {grados:+.0f} timeout")

    # ================================================================
    # HANDLERS — TESTS EN TIERRA (no mueven el dron)
    # ================================================================

    def _h_test_gimbal(self, data):
        dron = self.dron
        t = self.transcurrido
        if t < 0.1:
            dron.gimbal_abajo()
            self.mensaje = "Gimbal -> abajo"
        elif M.T_GIMBAL < t < M.T_GIMBAL + 0.2:
            dron.gimbal_frente()
            self.mensaje = "Gimbal -> frente"
        elif t > 2 * M.T_GIMBAL:
            self.cambiar(Estado.IDLE, "Test de gimbal completado")

    def _h_test_vision(self, data): # cubre tests de vision
        # 'C=' es el CENTRO ABSOLUTO en pixeles del frame procesado
        # (mismo sistema que data['cx'] en TEST_CAJAS y CAJAS_SOLO).
        # Los candidatos se guardan en self._candidatos_actuales para
        # inspeccion externa (logging, calibracion, replays).   <-- CAMBIO
        if self.estado == Estado.TEST_BEBES:
            if not data or "total" not in data:
                self.mensaje = "BEBES: sin datos"
                return
            firmas = "  ".join(
                f"{k}:{'OK' if data['confirmados'][k] else '--'}"
                f"({data['hits'][k]})" for k in ("red", "gray", "blue"))
            est = "ACTIVO" if data["activo"] else "inactivo"
            self.mensaje = (f"BEBES: {data['total']}  |  {firmas}  |  "
                            f"{est} t={data['t']:.1f}s")
            return


        # No toca sticks: sirve en el suelo o con el dron apagado.
        if data and data["detected"]:
            if self.estado == Estado.TEST_CAJAS:
                self.mensaje = (
                    f"CAJA  err=({data['error_x']:+d},{data['error_y']:+d})  "
                    f"area={data['area']:.0f}  AR={data['aspect_ratio']:.2f}  "
                    f"ang={data['angulo']:+.0f}  cand={data['n_candidatos']}")
            elif self.estado == Estado.TEST_ARUCO:
                self.mensaje = (
                    f"ARUCO id={data['id']}  "
                    f"err=({data['error_x']:+d},{data['error_y']:+d})  "
                    f"z={data['z']:.2f}m  giro={data['giro_sugerido']:+.0f}")
            elif self.estado == Estado.TEST_VENTANA:
                self.mensaje = (
                    f"VENTANA {data['color']}  "
                    f"err=({data['error_x']:+d},{data['error_y']:+d})  "
                    f"hueco={data['ancho_px']}x{data['alto_px']}  "
                    f"AR={data['aspect_ratio']:.2f}")
            else:  # TEST_BARRAS
                self.mensaje = (
                    f"BARRA {data['color']} -> {data['accion'].upper()}  "
                    f"ajuste={data['ajuste_px']:+.0f}px  "
                    f"{'LIBRE' if data['libre'] else 'CORREGIR'}  "
                    f"ang={data['angulo']:+.0f}  n={data['n_barras']}")

            if self.estado in (Estado.TEST_CAJAS, Estado.TEST_ARUCO,
                               Estado.TEST_VENTANA):
                _, _, ok = self.centrado(data)
                if ok:
                    self.mensaje += "  [CENTRADO]"
        else:
            nombres = {Estado.TEST_CAJAS: "caja",
                       Estado.TEST_ARUCO: "ArUco",
                       Estado.TEST_VENTANA: "ventana",
                       Estado.TEST_BARRAS: "barras"}
            self.mensaje = f"Sin deteccion de {nombres[self.estado]}"

    def _h_test_gimbal_poses(self, data):
        """Test en tierra: recorre las poses de gimbal (pitch, yaw) sin
        despegar ni mover sticks.

        Poses en paso.params["poses"] (default M.GIMBAL_CUARTO_OSCURO_POSES).
        Se mantiene en cada pose t_espera segundos tras dejarla aplicar.
        """
        dron = self.dron
        params = self.paso_actual.params if self.paso_actual else {}
        poses    = params.get("poses", M.GIMBAL_CUARTO_OSCURO_POSES)
        t_espera = params.get("t_espera", M.T_ESPERA_POSE_CUARTO_OSCURO)
        t_gimbal = params.get("t_gimbal", M.T_GIMBAL_POSE_CUARTO_OSCURO)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._tg_pose_idx = 0
            self._tg_fase = "gimbal_pose"
            self._tg_t_inicio = time.time()
            #if poses:
                #pitch, yaw = poses[0]
                #dron.gimbal_pitch_yaw(float(pitch), float(yaw))
            dron.gimbal_yaw(25)
            #dron.gimbal_pitch(-25)
            self.t_estado = time.time()

        if self._tg_fase == "gimbal_pose":
            p = poses[self._tg_pose_idx]
            self.mensaje = (f"Test gimbal: pose {self._tg_pose_idx+1}/{len(poses)} "
                            f"(pitch={p[0]:.0f}, yaw={p[1]:.0f})  "
                            f"{time.time()-self._tg_t_inicio:.1f}/{t_gimbal:.1f}s")
            if time.time() - self._tg_t_inicio >= t_gimbal:
                self._tg_fase = "esperar"
                self.t_estado = time.time()
                self.mensaje = "Test gimbal: observando..."
            return

        # Fase "esperar"
        self.mensaje = (f"Test gimbal: pose {self._tg_pose_idx+1}/{len(poses)}  "
                        f"{self.transcurrido:.1f}/{t_espera:.1f}s")
        if self.transcurrido >= t_espera:
            self._tg_pose_idx += 1
            if self._tg_pose_idx < len(poses):
                pitch, yaw = poses[self._tg_pose_idx]
                dron.gimbal_pitch_yaw(float(pitch), float(yaw))
                self._tg_fase = "gimbal_pose"
                self._tg_t_inicio = time.time()
                self.t_estado = time.time()
            else:
                self.cambiar(Estado.IDLE, "Test gimbal completado")

    # ================================================================
    # HANDLERS — MISION SOLO VUELO - Tecla 3
    # ================================================================

    def _h_solo_vuelo(self, data):
        self.sticks_de_fase()
        self.dron.detener()
        self.mensaje = (f"En vuelo estacionario  "
                        f"h~{self.dron.altura_estimada():.2f}m  "
                        f"ESC:manual  ESPACIO:aterrizar")


    # ================================================================
    # HANDLERS — MISION CAJAS - Tecla 4
    # ================================================================
    def _h_cajas_solo(self, data):
        """Mision CAJAS con sub-fases internas.

        Sub-fases:
            subir -> gimbal -> buscar -> centrar
            -> descender -> esperar -> subir_vuelta -> (avanza paso)

        Ramas de fallo: cualquier timeout o perdida de caja lleva a
        "subir_vuelta", que recupera ALTURA_CAJAS_M y llama a
        _avanzar_paso(). No hay salida lateral propia: el siguiente
        Paso de la mision decide el desplazamiento.

        - buscar: avanza lento; 3 frames seguidos con deteccion -> centrar.
        - centrar: lazo proporcional puro (sin descender). 8 frames dentro
        de deadband -> descender. Si pierde la caja -> recuperar.
        - recuperar: hover hasta 4 s buscando la caja; si la recupera
        (3 frames seguidos) -> centrar; si no -> subir_vuelta.
        - descender: baja manteniendo el centrado. El tiempo de descenso
        solo cuenta mientras ve la caja; si se pierde, se detiene sin
        bajar. Si supera TIMEOUT_DESCENSO_CAJAS -> subir_vuelta.
        - esperar: quieto encima de la caja 3 s.
        - subir_vuelta: vuelve a subir hasta ALTURA_CAJAS_M y avanza paso.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_cajas = "subir"
            self._frames_caja_detectado = 0

        # --- Sub-fase: subir (altura de busqueda) ---
        if self._fase_cajas == "subir":
            h = dron.altura_estimada()
            if h >= M.ALTURA_CAJAS_M or self.transcurrido > M.T_SUBIDA_MAX_CAJAS:
                dron.detener()
                self._fase_cajas = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Bajando gimbal..."
            else:
                dron.mover(arriba=M.V_SUBIDA_CAJAS)
                self.mensaje = (f"Subiendo {h:.2f}/{M.ALTURA_CAJAS_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_CAJAS:.0f}s")

        # --- Sub-fase: gimbal abajo ---
        elif self._fase_cajas == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Bajando gimbal..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "caja"
                self._frames_caja_detectado = 0
                self._fase_cajas = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando cajas..."

        # --- Sub-fase: buscar (avance lento) ---
        elif self._fase_cajas == "buscar":
            if data and data["detected"]:
                self._frames_caja_detectado += 1
                dron.detener()
                self.mensaje = (f"Caja vista {self._frames_caja_detectado}/"
                                f"{M.FRAMES_CAJA_CONFIRMADO}  "
                                f"err=({data['error_x']:+d},"
                                f"{data['error_y']:+d})")
                if self._frames_caja_detectado >= M.FRAMES_CAJA_CONFIRMADO:
                    self._frames_caja_detectado = 0
                    self.frames_centrado = 0
                    self._fase_cajas = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando caja..."
            else:
                self._frames_caja_detectado = 0
                if self.transcurrido > M.T_AVANCE_MAX_CAJAS:
                    dron.detener()
                    self._fase_cajas = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = "Sin cajas; subiendo y saliendo"
                else:
                    dron.mover(adelante=M.V_AVANCE_CAJAS)
                    self.mensaje = (f"Avanzando lento buscando cajas "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_AVANCE_MAX_CAJAS:.0f}s")

        # --- Sub-fase: centrar (lazo puro, sin descender) ---
        elif self._fase_cajas == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._frames_caja_detectado = 0
                self._fase_cajas = "recuperar"
                self.t_estado = time.time()
                self.mensaje = "Caja perdida; buscando..."
            else:
                adelante, derecha, ok = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrando caja  "
                                f"err=({data['error_x']},"
                                f"{data['error_y']})")
                if self.confirmar_centrado(ok):
                    dron.detener()
                    self._descenso_acum = 0.0
                    self._t_prev_descenso = time.time()
                    self._fase_cajas = "descender"
                    self.t_estado = time.time()
                    self.mensaje = "Caja centrada; descendiendo"
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    dron.detener()
                    self._fase_cajas = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = "Timeout centrando; subiendo y saliendo"

        # --- Sub-fase: recuperar (hover buscando la caja) ---
        elif self._fase_cajas == "recuperar":
            dron.detener()
            if data and data["detected"]:
                self._frames_caja_detectado += 1
                self.mensaje = (f"Recuperando caja "
                                f"{self._frames_caja_detectado}/"
                                f"{M.FRAMES_CAJA_CONFIRMADO}  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_RECUPERAR_CAJA_CAJAS:.1f}s")
                if self._frames_caja_detectado >= M.FRAMES_CAJA_CONFIRMADO:
                    self._frames_caja_detectado = 0
                    self.frames_centrado = 0
                    self._fase_cajas = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Caja recuperada; centrando"
            else:
                self._frames_caja_detectado = 0
                if self.transcurrido > M.T_RECUPERAR_CAJA_CAJAS:
                    self._fase_cajas = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = ("Caja no recuperada; "
                                    "subiendo y saliendo")
                else:
                    self.mensaje = (f"Caja perdida - hover "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_RECUPERAR_CAJA_CAJAS:.1f}s")

        # --- Sub-fase: descender (baja y mantiene el centrado) ---
        elif self._fase_cajas == "descender":
            ahora = time.time()
            dt = min(ahora - self._t_prev_descenso, 0.2)
            self._t_prev_descenso = ahora

            if data and data["detected"]:
                h = dron.altura_estimada()
                adelante, derecha, _ = self.centrado(data)

                # 1) Criterio principal: altura objetivo alcanzada.
                if h <= M.ALTURA_SOBRE_CAJA_M:
                    dron.detener()
                    self._fase_cajas = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = (f"Altura {h:.2f}m alcanzada "
                                    f"(objetivo {M.ALTURA_SOBRE_CAJA_M:.2f}m); "
                                    f"manteniendo")
                else:
                    # 2) Seguimos bajando y centrando.
                    dron.mover(adelante=adelante, derecha=derecha,
                            arriba=-M.V_DESCENSO_CAJAS)
                    self._descenso_acum += dt
                    self.mensaje = (f"Descendiendo {h:.2f}/"
                                    f"{M.ALTURA_SOBRE_CAJA_M:.2f}m  "
                                    f"{self._descenso_acum:.1f}/"
                                    f"{M.T_DESCENSO_CAJAS:.1f}s")
            else:
                dron.detener()
                self.mensaje = "Caja perdida - descenso en pausa"

            # --- Fallbacks de seguridad (solo si seguimos en "descender") ---
            if self._fase_cajas == "descender":
                if self._descenso_acum >= M.T_DESCENSO_CAJAS:
                    # Techo de tiempo por si el barómetro no baja:
                    # el dron se queda a la altura a la que esté.
                    dron.detener()
                    self._fase_cajas = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = ("Tiempo de descenso agotado; "
                                    "manteniendo altura actual")
                elif self.transcurrido > M.TIMEOUT_DESCENSO_CAJAS:
                    dron.detener()
                    self._fase_cajas = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = "Timeout descendiendo; subiendo y saliendo"


        # --- Sub-fase: esperar (quieto encima de la caja) ---
        elif self._fase_cajas == "esperar":
            if data and data["detected"]:
                adelante, derecha, _ = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
            else:
                dron.detener()
            self.mensaje = (f"Sobre la caja "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CAJAS:.1f}s")
            if self.transcurrido > M.T_ESPERA_CAJAS:
                dron.detener()
                self._fase_cajas = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Volviendo a subir"

        # --- Sub-fase: subir_vuelta (recupera altura y cierra el paso) ---
        elif self._fase_cajas == "subir_vuelta":
            h = dron.altura_estimada()
            if h >= M.ALTURA_CAJAS_M or self.transcurrido > M.T_SUBIDA_MAX_CAJAS:
                dron.detener()
                self.detector = None
                self.t_estado = time.time()
                self._avanzar_paso("Cajas completadas altura lista")
            else:
                dron.mover(arriba=M.V_SUBIDA_CAJAS)
                self.mensaje = (f"Subiendo {h:.2f}/{M.ALTURA_CAJAS_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_CAJAS:.0f}s")

    # ================================================================
    # HANDLERS — MISION CAJAS_LATERAL - Tecla n
    # ================================================================

    def _h_cajas_lateral(self, data):
        """Mision CAJAS_LATERAL (tecla n).

        El dron YA ESTA EN EL AIRE cuando arranca esta mision: no hay
        fase de subida inicial.

        Sub-fases:
            gimbal -> buscar -> centrar -> descender -> esperar
            -> subir_vuelta -> salida_derecha -> _avanzar_paso (Land)

        Ramas de fallo:
            - buscar: si agota T_BUSQUEDA_LATERAL_CAJAS_MAX -> _avanzar_paso.
            - centrar: si pierde la caja -> recuperar.
            - recuperar: 10 s de hover; si no la recupera -> subir_vuelta
              (sube a altura de mision y hace la salida lateral antes de
              aterrizar, en lugar de retroceder).
            - descender: si pierde la caja, pausa el descenso sin bajar.

        Reutiliza self.centrado() (2 ejes) para que el descenso y el hover
        mantengan la caja centrada, igual que CAJAS_SOLO (tecla 4). La
        diferencia con CAJAS_SOLO es:
            - no hay fase subir al principio (ya estamos en el aire);
            - la busqueda es LATERAL a la derecha, no avance frontal;
            - el final es salida lateral (N impulsos) en vez de retroceso.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_cajas_lat = "gimbal"
            self._frames_caja_lat_detectado = 0
            self._descenso_lat_acum = 0.0
            self._t_prev_descenso_lat = time.time()

        # --- Sub-fase: gimbal abajo ---
        if self._fase_cajas_lat == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Bajando gimbal..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "caja"
                self._frames_caja_lat_detectado = 0
                self._fase_cajas_lat = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando caja (avance lateral derecha)..."

        # --- Sub-fase: buscar (avance lateral derecha) ---
        elif self._fase_cajas_lat == "buscar":
            if data and data["detected"]:
                self._frames_caja_lat_detectado += 1
                dron.detener()
                self.mensaje = (
                    f"Caja vista {self._frames_caja_lat_detectado}/"
                    f"{M.FRAMES_CAJA_LATERAL_CONFIRMADO}  "
                    f"err=({data['error_x']:+d},{data['error_y']:+d})")
                if (self._frames_caja_lat_detectado
                        >= M.FRAMES_CAJA_LATERAL_CONFIRMADO):
                    self._frames_caja_lat_detectado = 0
                    self.frames_centrado = 0
                    self._fase_cajas_lat = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando caja..."
            else:
                self._frames_caja_lat_detectado = 0
                if self.transcurrido > M.T_BUSQUEDA_LATERAL_CAJAS_MAX:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("Caja no encontrada; aterrizando")
                else:
                    dron.mover(derecha=M.V_BUSQUEDA_LATERAL_CAJAS)
                    self.mensaje = (
                        f"Buscando caja a la derecha "
                        f"{self.transcurrido:.1f}/"
                        f"{M.T_BUSQUEDA_LATERAL_CAJAS_MAX:.0f}s")

        # --- Sub-fase: centrar (lazo puro, sin descender) ---
        elif self._fase_cajas_lat == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._frames_caja_lat_detectado = 0
                self._fase_cajas_lat = "recuperar"
                self.t_estado = time.time()
                self.mensaje = "Caja perdida; buscando..."
            else:
                adelante, derecha, ok = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrando caja  "
                                f"err=({data['error_x']},"
                                f"{data['error_y']})")
                if self.confirmar_centrado(ok):
                    dron.detener()
                    self._descenso_lat_acum = 0.0
                    self._t_prev_descenso_lat = time.time()
                    self._fase_cajas_lat = "descender"
                    self.t_estado = time.time()
                    self.mensaje = "Caja centrada; descendiendo"
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    dron.detener()
                    self._fase_cajas_lat = "recuperar"
                    self.t_estado = time.time()
                    self.mensaje = "Timeout centrando; recuperando"

        # --- Sub-fase: recuperar (hover buscando la caja) ---
        elif self._fase_cajas_lat == "recuperar":
            dron.detener()
            if data and data["detected"]:
                self._frames_caja_lat_detectado += 1
                self.mensaje = (
                    f"Recuperando caja "
                    f"{self._frames_caja_lat_detectado}/"
                    f"{M.FRAMES_CAJA_LATERAL_CONFIRMADO}  "
                    f"{self.transcurrido:.1f}/"
                    f"{M.T_RECUPERAR_CAJA_LATERAL:.1f}s")
                if (self._frames_caja_lat_detectado
                        >= M.FRAMES_CAJA_LATERAL_CONFIRMADO):
                    self._frames_caja_lat_detectado = 0
                    self.frames_centrado = 0
                    self._fase_cajas_lat = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Caja recuperada; centrando"
            else:
                self._frames_caja_lat_detectado = 0
                if self.transcurrido > M.T_RECUPERAR_CAJA_LATERAL:
                    # No aparecio: subimos a altura de mision y hacemos
                    # los desplazamientos laterales antes de aterrizar.
                    # subir_vuelta -> salida_derecha -> _avanzar_paso (Land).
                    dron.detener()
                    self.detector = None
                    self._fase_cajas_lat = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = ("Caja no recuperada; subiendo a "
                                    "altura de mision")
                else:
                    self.mensaje = (f"Caja perdida - hover "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_RECUPERAR_CAJA_LATERAL:.1f}s")

        # --- Sub-fase: descender (baja y mantiene el centrado 2 ejes) ---
        elif self._fase_cajas_lat == "descender":
            ahora = time.time()
            dt = min(ahora - self._t_prev_descenso_lat, 0.2)
            self._t_prev_descenso_lat = ahora

            if data and data["detected"]:
                adelante, derecha, _ = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha,
                           arriba=-M.V_DESCENSO_LATERAL_CAJAS)
                self._descenso_lat_acum += dt
                self.mensaje = (f"Descendiendo {self._descenso_lat_acum:.1f}/"
                                f"{M.T_DESCENSO_LATERAL_CAJAS:.1f}s  "
                                f"h~{dron.altura_estimada():.2f}m")
            else:
                dron.detener()
                self.mensaje = "Caja perdida - descenso en pausa"

            if self._descenso_lat_acum >= M.T_DESCENSO_LATERAL_CAJAS:
                dron.detener()
                self._fase_cajas_lat = "esperar"
                self.t_estado = time.time()
                self.mensaje = "Altura de inspeccion; manteniendo"
            elif self.transcurrido > M.TIMEOUT_DESCENSO_LATERAL_CAJAS:
                dron.detener()
                self._fase_cajas_lat = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Timeout descendiendo; subiendo"

        # --- Sub-fase: esperar (hover 15 s sobre la caja, centrado) ---
        elif self._fase_cajas_lat == "esperar":
            if data and data["detected"]:
                adelante, derecha, _ = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
            else:
                dron.detener()
            self.mensaje = (f"Sobre la caja "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_SOBRE_CAJA_LATERAL:.1f}s")
            if self.transcurrido > M.T_ESPERA_SOBRE_CAJA_LATERAL:
                dron.detener()
                self._fase_cajas_lat = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Volviendo a subir"

        # --- Sub-fase: subir_vuelta (recupera altura de mision) ---
        elif self._fase_cajas_lat == "subir_vuelta":
            h = dron.altura_estimada()
            if (h >= M.ALTURA_CAJAS_LATERAL_M
                    or self.transcurrido > M.T_SUBIDA_MAX_LATERAL_CAJAS):
                dron.detener()
                self.detector = None
                self._fase_cajas_lat = "salida_derecha"
                self.t_estado = time.time()
                self.mensaje = "Altura recuperada; saliendo a la derecha"
            else:
                dron.mover(arriba=M.V_SUBIDA_LATERAL_CAJAS)
                self.mensaje = (f"Subiendo {h:.2f}/"
                                f"{M.ALTURA_CAJAS_LATERAL_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_LATERAL_CAJAS:.0f}s")

        # --- Sub-fase: salida_derecha (N impulsos laterales) ---
        # Sustituye al retroceso de CAJAS_SOLO. Movimiento lateral puro:
        # N_IMPULSOS * T_IMPULSO segundos de stick lateral. Configurable
        # todo desde misiones_3_expo.py.
        elif self._fase_cajas_lat == "salida_derecha":
            t_total = (M.CAJAS_LATERAL_N_IMPULSOS
                       * M.CAJAS_LATERAL_T_IMPULSO)
            if self.transcurrido < t_total:
                dron.mover(derecha=M.CAJAS_LATERAL_V_LATERAL)
                self.mensaje = (f"Salida derecha "
                                f"{self.transcurrido:.1f}/"
                                f"{t_total:.1f}s  "
                                f"({M.CAJAS_LATERAL_N_IMPULSOS} impulsos)")
            else:
                dron.detener()
                self.detector = None
                self._avanzar_paso("Salida lateral completa; aterrizando")






    def _h_ir_a_cajas(self, data):
        """Avanza comprobando ArUco entre impulsos, con subida inicial y
        plan de bloques.

        Sub-fases:
            subir -> avanzando <-> pausa -> girando -> avanzando... -> fin

        params:
            aruco_id    ID del ArUco a buscar
            modo_giro   "heading" (brújula) | "aruco" (con el marcador)
            altura      altura objetivo antes de empezar (m)
            plan        plan de bloques
            v           velocidad de avance
            t_impulso   duración de un impulso
            t_pausa     duración de la pausa de detección
            grados_giro grados del giro del bloque "girar"
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params
        aruco_id  = params.get("aruco_id", M.ARUCO_ID)
        modo_giro = params.get("modo_giro", "heading")
        altura    = params.get("altura", M.ALTURA_IR_A_CAJAS_M)
        plan      = params.get("plan", M.IR_A_CAJAS_PLAN)
        v         = params.get("v", M.V_IR_A_CAJAS)
        t_imp     = params.get("t_impulso", M.T_IMPULSO_IR_A_CAJAS)
        t_pausa   = params.get("t_pausa", M.T_PAUSA_IR_A_CAJAS)
        grados    = params.get("grados_giro", M.GRADOS_GIRO_IR_A_CAJAS)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self.aruco.set_target_id(
                aruco_id, M.ARUCO_TAMANOS_M[aruco_id])
            # NO detector aquí: se activa al final de "esperar_gimbal"
            self._ir_modo_giro = modo_giro
            self._ir_fase = "subir"           # subir | esperar_gimbal | avanzando | pausa | girando
            self._ir_bloque_idx = 0
            self._ir_impulso_idx = 0
            self._ir_t_fase_inicio = time.time()
            self._ir_frames_det = 0
            self._ir_skip_det = M.IR_A_CAJAS_SKIP_DET
            dron.gimbal_abajo()               # empieza a bajar en paralelo a la subida

        # --- Sub-fase: subir a altura de misión ---
        if self._ir_fase == "subir":
            h = dron.altura_estimada()
            if h >= altura or self.transcurrido > M.T_SUBIDA_MAX_IR_A_CAJAS:
                dron.detener()
                self._ir_fase = "esperar_gimbal"
                self.t_estado = time.time()
                self.mensaje = "Altura alcanzada; esperando gimbal..."
            else:
                dron.mover(arriba=M.V_SUBIDA_IR_A_CAJAS)
                self.mensaje = (f"Subiendo {h:.2f}/{altura:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_IR_A_CAJAS:.1f}s")
            return

        # --- Sub-fase: esperar gimbal Y activar detección ---
        if self._ir_fase == "esperar_gimbal":
            dron.detener()
            t_settle = params.get("t_gimbal_settle", M.T_GIMBAL_SETTLE)
            self.mensaje = (f"Esperando gimbal {self.transcurrido:.1f}/"
                            f"{t_settle:.1f}s")
            if self.transcurrido >= t_settle:
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self._ir_fase = "avanzando"
                self._ir_t_fase_inicio = time.time()
                self._ir_frames_det = 0
                self.mensaje = "Gimbal listo; empezando navegación"
            return

        # Si el plan termino sin ver ArUco, termina el paso
        if self._ir_bloque_idx >= len(plan):
            dron.detener()
            self.detector = None
            self._avanzar_paso("IR_A_CAJAS: plan agotado sin ArUco")
            return

        direccion, total_impulsos = plan[self._ir_bloque_idx]

        # --- Bloque: girar ---
        if direccion == "girar":
            if self._ir_fase != "girando":
                self._ir_fase = "girando"
                if self._ir_modo_giro == "aruco" and data and data["detected"]:
                    # Girar con el marcador
                    err = normaliza_angulo(data["angulo"] - M.ANGULO_OBJETIVO_ARUCO)
                    if M.INVERTIR_GIRO_ARUCO:
                        err = -err
                    dron.iniciar_giro(err)
                    self.mensaje = f"Giro con ArUco: {err:+.1f}deg"
                else:
                    # Heading (o fallback si no ve el ArUco)
                    dron.iniciar_giro(grados)
                    self.mensaje = f"Giro por brujula: {grados:+.0f}deg"
                self.t_estado = time.time()
            terminado, err_c = dron.paso_giro()
            self.mensaje = (f"Girando  err={err_c:+.1f}deg  "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_GIRO_IR_A_CAJAS:.1f}s")
            if terminado:
                dron.detener()
                self._ir_bloque_idx += 1
                self._ir_impulso_idx = 0
                self._ir_fase = "avanzando"
                self._ir_t_fase_inicio = time.time()
                self._ir_frames_det = 0
                self.mensaje = "Giro completo; siguiente bloque"
            elif self.transcurrido > M.T_GIRO_IR_A_CAJAS:
                dron.detener()
                self.aviso(f"giro {grados:+.0f} no cerro (err={err_c:+.1f})")
                self._ir_bloque_idx += 1
                self._ir_impulso_idx = 0
                self._ir_fase = "avanzando"
                self._ir_t_fase_inicio = time.time()
                self._ir_frames_det = 0
                self.mensaje = "Giro con timeout; siguiente bloque"
            return

        # --- Bloques direccionales (adelante / derecha / izquierda) ---
        if self._ir_fase == "avanzando":
            ahora = time.time()
            dt = ahora - self._ir_t_fase_inicio
            if dt < t_imp:
                if direccion == "adelante":
                    dron.mover(adelante=v)
                elif direccion == "derecha":
                    dron.mover(derecha=v)
                elif direccion == "izquierda":
                    dron.mover(derecha=-v)
                skip_txt = (f"  skip={self._ir_skip_det}"
                            if self._ir_skip_det > 0 else "")
                self.mensaje = (f"IR_A_CAJAS {direccion} "
                                f"{self._ir_impulso_idx + 1}/{total_impulsos}  "
                                f"{dt:.2f}/{t_imp:.2f}s{skip_txt}")
            else:
                dron.detener()
                self._ir_fase = "pausa"
                self._ir_t_fase_inicio = time.time()
                self._ir_frames_det = 0
                self.mensaje = "Pausa de deteccion..."

        elif self._ir_fase == "pausa":
            dron.detener()
            ahora = time.time()
            dt = ahora - self._ir_t_fase_inicio

            if self._ir_skip_det > 0:
                self._ir_frames_det = 0
                self.mensaje = (f"Skip deteccion "
                                f"({self._ir_skip_det} restantes)  "
                                f"{dt:.2f}/{t_pausa:.2f}s")
            elif data and data["detected"]:
                self._ir_frames_det += 1
                if self._ir_frames_det >= M.FRAMES_IR_A_CAJAS_CONFIRMADO:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("ArUco visto durante IR_A_CAJAS")
                    return
                self.mensaje = (f"ArUco visto {self._ir_frames_det}/"
                                f"{M.FRAMES_IR_A_CAJAS_CONFIRMADO}  "
                                f"z={data['z']:.2f}m")
            else:
                self._ir_frames_det = 0
                self.mensaje = (f"Pausa {dt:.2f}/{t_pausa:.2f}s  "
                                f"bloque {self._ir_bloque_idx + 1}/"
                                f"{len(plan)}  "
                                f"impulso {self._ir_impulso_idx + 1}/"
                                f"{total_impulsos}")

            if dt >= t_pausa:
                if self._ir_skip_det > 0:
                    self._ir_skip_det -= 1
                self._ir_impulso_idx += 1
                if self._ir_impulso_idx >= total_impulsos:
                    self._ir_bloque_idx += 1
                    self._ir_impulso_idx = 0
                self._ir_fase = "avanzando"
                self._ir_t_fase_inicio = time.time()
                self._ir_frames_det = 0
                self.mensaje = "Siguiente impulso..."
    
    def _h_salir_cajas(self, data):
        """Sale de cajas moviéndose lateralmente y gira 180 grados.

        Sub-fases:
            avanzando <-> pausa -> (alineando -> girando | volver_yaw -> girando)

        Si ve el ArUco `aruco_id` en una pausa: se alinea con él y gira 180.
        Si agota el plan: vuelve al yaw de despegue y gira 180.

        params:
            buscar_aruco   si True, activa deteccion
            aruco_id       ID del ArUco a buscar
            plan           plan de bloques (por defecto [("derecha", 2)])
            grados_giro    grados del giro final (por defecto 180)
            v, t_impulso, t_pausa, skip_det
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params
        buscar   = params.get("buscar_aruco", False)
        aruco_id = params.get("aruco_id", M.ARUCO_ID)
        plan     = params.get("plan", M.SALIR_CAJAS_PLAN)
        v        = params.get("v", M.V_SALIR_CAJAS)
        t_imp    = params.get("t_impulso", M.T_IMPULSO_SALIR_CAJAS)
        t_pausa  = params.get("t_pausa", M.T_PAUSA_SALIR_CAJAS)
        grados   = params.get("grados_giro", M.GRADOS_GIRO_SALIR_CAJAS)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            if buscar:
                self.aruco.set_target_id(
                    aruco_id, M.ARUCO_TAMANOS_M[aruco_id])
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
            else:
                self.detector = None
            self._salir_fase = "avanzando"  # avanzando|pausa|alineando|volver_yaw|girando
            self._salir_bloque_idx = 0
            self._salir_impulso_idx = 0
            self._salir_t_fase_inicio = time.time()
            self._salir_frames_det = 0
            self._salir_skip_det = M.SALIR_CAJAS_SKIP_DET
            self._salir_yaw_iniciado = False

        # --- Sub-fase: girando (la de 180 grados) ---
        if self._salir_fase == "girando":
            if not self._salir_yaw_iniciado:
                self._salir_yaw_iniciado = True
                dron.iniciar_giro(grados)
                self.t_estado = time.time()
            terminado, err = dron.paso_giro()
            self.mensaje = f"Giro {grados:+.0f}deg  err={err:+.1f}"
            if terminado or self.transcurrido > M.T_GIRO_SALIR_CAJAS:
                if not terminado:
                    self.aviso(f"giro {grados:+.0f} no cerro (err={err:+.1f})")
                dron.detener()
                self.detector = None
                self._avanzar_paso("Salida de cajas completa")
            return

        # --- Sub-fase: alineando con el ArUco (antes de girar 180) ---
        if self._salir_fase == "alineando":
            if not (data and data["detected"]):
                dron.detener()
                self.mensaje = "Alineando: esperando ArUco..."
                if self.transcurrido > M.TIMEOUT_ALINEAR_ARUCO:
                    dron.detener()
                    self.aviso("sin ArUco para alinear; girando igual")
                    self._salir_fase = "girando"
                    self._salir_yaw_iniciado = False
                    self.t_estado = time.time()
                return
            # En cuanto lo ve, fija el giro por brujula y pasa a girando
            err = normaliza_angulo(data["angulo"] - M.ANGULO_OBJETIVO_ARUCO)
            if M.INVERTIR_GIRO_ARUCO:
                err = -err
            dron.iniciar_giro(err)
            self._salir_fase = "girando"
            self._salir_yaw_iniciado = True
            self.t_estado = time.time()
            self.mensaje = f"Alineado con ArUco; girando {err:+.1f}deg"
            return

        # --- Sub-fase: volver al yaw de despegue ---
        if self._salir_fase == "volver_yaw":
            if not self._salir_yaw_iniciado:
                self._salir_yaw_iniciado = True
                if not dron.volver_a_yaw_despegue():
                    self.aviso("sin yaw de despegue; girando 180 directamente")
                    self._salir_fase = "girando"
                    self._salir_yaw_iniciado = False
                    self.t_estado = time.time()
                    return
                self.t_estado = time.time()
            terminado, err = dron.paso_giro()
            self.mensaje = f"Volviendo a yaw de despegue  err={err:+.1f}"
            if terminado:
                dron.detener()
                self._salir_fase = "girando"
                self._salir_yaw_iniciado = False
                self.t_estado = time.time()
                self.mensaje = "Yaw recuperado; girando 180"
            elif self.transcurrido > M.T_GIRO_DESPEGUE_MAX:
                dron.detener()
                self._salir_fase = "girando"
                self._salir_yaw_iniciado = False
                self.t_estado = time.time()
                self.mensaje = "Yaw timeout; girando 180 igual"
            return

        # Si el plan termino y no vimos el ArUco -> volver_yaw y girar
        if self._salir_bloque_idx >= len(plan):
            dron.detener()
            self._salir_fase = "volver_yaw"
            self._salir_yaw_iniciado = False
            self.t_estado = time.time()
            self.mensaje = "Sin ArUco; volviendo a yaw de despegue"
            return

        direccion, total_impulsos = plan[self._salir_bloque_idx]

        if direccion == "girar":
            # Si el plan trae "girar", lo tratamos como el giro final directo
            self._salir_fase = "girando"
            self._salir_yaw_iniciado = False
            self.t_estado = time.time()
            return

        # --- Bloques direccionales ---
        if self._salir_fase == "avanzando":
            ahora = time.time()
            dt = ahora - self._salir_t_fase_inicio
            if dt < t_imp:
                if direccion == "adelante":
                    dron.mover(adelante=v)
                elif direccion == "derecha":
                    dron.mover(derecha=v)
                elif direccion == "izquierda":
                    dron.mover(derecha=-v)
                skip_txt = (f"  skip={self._salir_skip_det}"
                            if self._salir_skip_det > 0 else "")
                self.mensaje = (
                    f"SALIR_CAJAS {direccion} "
                    f"{self._salir_impulso_idx + 1}/{total_impulsos}  "
                    f"{dt:.2f}/{t_imp:.2f}s{skip_txt}")
            else:
                dron.detener()
                self._salir_fase = "pausa"
                self._salir_t_fase_inicio = time.time()
                self._salir_frames_det = 0
                self.mensaje = "Pausa de deteccion..."

        elif self._salir_fase == "pausa":
            dron.detener()
            ahora = time.time()
            dt = ahora - self._salir_t_fase_inicio

            if buscar and self._salir_skip_det == 0:
                if data and data["detected"]:
                    self._salir_frames_det += 1
                    if self._salir_frames_det >= M.FRAMES_SALIR_CAJAS_CONFIRMADO:
                        dron.detener()
                        self._salir_fase = "alineando"
                        self.t_estado = time.time()
                        self.mensaje = "ArUco visto; alineando antes de girar 180"
                        return
                    self.mensaje = (f"ArUco visto {self._salir_frames_det}/"
                                    f"{M.FRAMES_SALIR_CAJAS_CONFIRMADO}  "
                                    f"z={data['z']:.2f}m")
                else:
                    self._salir_frames_det = 0
                    self.mensaje = (f"Pausa {dt:.2f}/{t_pausa:.2f}s  "
                                    f"impulso {self._salir_impulso_idx + 1}/"
                                    f"{total_impulsos}")
            elif self._salir_skip_det > 0:
                self._salir_frames_det = 0
                self.mensaje = (f"Skip deteccion "
                                f"({self._salir_skip_det} restantes)  "
                                f"{dt:.2f}/{t_pausa:.2f}s")
            else:
                self.mensaje = (f"Pausa {dt:.2f}/{t_pausa:.2f}s  "
                                f"impulso {self._salir_impulso_idx + 1}/"
                                f"{total_impulsos}")

            if dt >= t_pausa:
                if self._salir_skip_det > 0:
                    self._salir_skip_det -= 1
                self._salir_impulso_idx += 1
                if self._salir_impulso_idx >= total_impulsos:
                    self._salir_bloque_idx += 1
                    self._salir_impulso_idx = 0
                self._salir_fase = "avanzando"
                self._salir_t_fase_inicio = time.time()
                self._salir_frames_det = 0
                self.mensaje = "Siguiente impulso..."
    
    def _h_avanzar_aruco(self, data):
        """Avanza en impulsos hacia el ArUco (estructura de IR_A_CAJAS).
        Al confirmar el ArUco, pasa a la sub-fase "centrando" (equivalente
        a la fase de centrado de _h_aruco_solo) y aterriza.

        Plan de bloques (params["plan"]):
            [("adelante", n), ("girar", 1), ("adelante", m), ...]
        - "adelante": N impulsos con pausa de deteccion. Si el ArUco aparece
        N frames seguidos, pasa a "centrando".
        - "girar": cierra un giro por brujula (mismo mecanismo que
        _h_aruco_alinear). No busca ArUco durante el giro.

        Sub-fases:
            avanzando -> pausa -> (avanzando | girando | centrando)
            centrando -> _avanzar_paso (que llevara a ATERRIZAJE)

        params:
            aruco_id      ID del ArUco objetivo
            plan          plan de bloques (por defecto M.AVANZAR_ARUCO_PLAN)
            v             velocidad de avance
            t_impulso     duracion de un impulso
            t_pausa       duracion de la pausa de deteccion
            grados_giro   grados del bloque "girar"
            skip_det      primeros impulsos sin deteccion
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params
        aruco_id = params.get("aruco_id", M.ARUCO_ID)
        plan     = params.get("plan", M.AVANZAR_ARUCO_PLAN)
        v        = params.get("v", M.V_AVANZAR_ARUCO)
        t_imp     = params.get("t_impulso", M.T_IMPULSO_AVANZAR_ARUCO)
        t_pausa  = params.get("t_pausa", M.T_PAUSA_AVANZAR_ARUCO)
        grados   = params.get("grados_giro", M.GRADOS_GIRO_AVANZAR_ARUCO)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self.aruco.set_target_id(
                aruco_id,
                M.ARUCO_TAMANOS_M[aruco_id])
            self.detector = "aruco"
            self.aruco.reiniciar_tracking()
            self._fase_av = "avanzando"   # "avanzando" | "pausa" | "girando" | "centrando"
            self._av_bloque_idx = 0
            self._av_impulso_idx = 0
            self._av_t_fase_inicio = time.time()
            self._av_frames_det = 0
            self._av_skip_det = M.AVANZAR_ARUCO_SKIP_DET
            self.frames_centrado = 0

        # --- Sub-fase: centrando (equivalente a _h_aruco_solo.centrar) ---
        if self._fase_av == "centrando":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_av = "pausa"
                self._av_t_fase_inicio = time.time()
                self._av_frames_det = 0
                self.mensaje = "ArUco perdido; re-buscando"
                return
            adelante, derecha, ok = self.centrado(data)
            dron.mover(adelante=adelante, derecha=derecha)
            self.mensaje = (f"Centrando ArUco z={data['z']:.2f}m "
                            f"err=({data['error_x']},{data['error_y']})")
            if self.confirmar_centrado(ok):
                dron.detener()
                self.detector = None
                self._avanzar_paso("Centrado sobre ArUco; aterrizando")
            elif self.transcurrido > M.TIMEOUT_CENTRADO:
                dron.detener()
                self.detector = None
                self._avanzar_paso("Timeout centrando; aterrizando")
            return

        # Si el plan termino sin ver ArUco, terminamos el paso (no hay nada
        # que centrar; el siguiente paso de la mision se encarga).
        if self._av_bloque_idx >= len(plan):
            dron.detener()
            self.detector = None
            self._avanzar_paso("AVANZAR_ARUCO: plan agotado sin ArUco")
            return

        direccion, total_impulsos = plan[self._av_bloque_idx]

        # --- Bloque: girar (mismo mecanismo que _h_aruco_alinear) ---
        if direccion == "girar":
            if self._fase_av != "girando":
                self._fase_av = "girando"
                dron.iniciar_giro(grados)
                self.t_estado = time.time()
            terminado, err = dron.paso_giro()
            self.mensaje = f"AVANZAR_ARUCO giro {grados:+.0f}deg  err={err:+.1f}"
            if terminado:
                dron.detener()
                self._av_bloque_idx += 1
                self._av_impulso_idx = 0
                self._fase_av = "avanzando"
                self._av_t_fase_inicio = time.time()
                self._av_frames_det = 0
                self.mensaje = "Giro completo; siguiente bloque"
            elif self.transcurrido > M.T_GIRO_AVANZAR_ARUCO:
                dron.detener()
                self.aviso(f"giro {grados:+.0f} no cerro (err={err:+.1f})")
                self._av_bloque_idx += 1
                self._av_impulso_idx = 0
                self._fase_av = "avanzando"
                self._av_t_fase_inicio = time.time()
                self._av_frames_det = 0
                self.mensaje = "Giro con timeout; siguiente bloque"
            return

        # --- Bloque: adelante ---
        if self._fase_av == "avanzando":
            ahora = time.time()
            dt = ahora - self._av_t_fase_inicio
            if dt < t_imp:
                dron.mover(adelante=v)
                skip_txt = (f"  skip={self._av_skip_det}"
                            if self._av_skip_det > 0 else "")
                self.mensaje = (
                    f"AVANZAR_ARUCO {self._av_impulso_idx + 1}/{total_impulsos}  "
                    f"{dt:.2f}/{t_imp:.2f}s{skip_txt}")
            else:
                dron.detener()
                self._fase_av = "pausa"
                self._av_t_fase_inicio = time.time()
                self._av_frames_det = 0
                self.mensaje = "Pausa de deteccion..."

        elif self._fase_av == "pausa":
            dron.detener()
            ahora = time.time()
            dt = ahora - self._av_t_fase_inicio

            if self._av_skip_det > 0:
                self._av_frames_det = 0
                self.mensaje = (f"Skip deteccion "
                                f"({self._av_skip_det} restantes)  "
                                f"{dt:.2f}/{t_pausa:.2f}s")
            elif data and data["detected"]:
                self._av_frames_det += 1
                if self._av_frames_det >= M.FRAMES_AVANZAR_ARUCO_CONFIRMADO:
                    dron.detener()
                    self._fase_av = "centrando"
                    self.t_estado = time.time()
                    self.frames_centrado = 0
                    self.mensaje = "ArUco confirmado; centrando"
                    return
                self.mensaje = (f"ArUco visto {self._av_frames_det}/"
                                f"{M.FRAMES_AVANZAR_ARUCO_CONFIRMADO}  "
                                f"z={data['z']:.2f}m  "
                                f"err=({data['error_x']:+d},{data['error_y']:+d})")
            else:
                self._av_frames_det = 0
                self.mensaje = (f"Pausa {dt:.2f}/{t_pausa:.2f}s  "
                                f"impulso {self._av_impulso_idx + 1}/"
                                f"{total_impulsos}")

            if dt >= t_pausa:
                if self._av_skip_det > 0:
                    self._av_skip_det -= 1
                self._av_impulso_idx += 1
                if self._av_impulso_idx >= total_impulsos:
                    self._av_bloque_idx += 1
                    self._av_impulso_idx = 0
                self._fase_av = "avanzando"
                self._av_t_fase_inicio = time.time()
                self._av_frames_det = 0
                self.mensaje = "Siguiente impulso..."

    def _h_avanzar_hacia_aruco(self, data):
        """Sube a una altura de mision, avanza recto a velocidad constante,
        para al confirmar el ArUco, gira segun modo_giro, y hace un hover
        final antes de pasar al siguiente paso.

        Sub-fases: subir -> avanzar -> girar -> esperar -> _avanzar_paso()

        params:
            aruco_id      ID del ArUco objetivo
            modo_giro     "heading" (brujula) | "aruco" (con el marcador)
            grados_giro   grados del giro (solo con modo_giro="heading")
            altura        altura objetivo antes de empezar (m)
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params
        direccion = params.get("direccion", "adelante")
        aruco_id  = params.get("aruco_id", M.ARUCO_ID)
        modo_giro = params.get("modo_giro", "heading")
        grados    = params.get("grados_giro", M.GRADOS_GIRO_AVANZAR_HACIA_ARUCO)
        altura    = params.get("altura", M.ALTURA_AVANZAR_HACIA_ARUCO_M)

        # --- Entrada al paso ---
        if not self._paso_iniciado:
            self._paso_iniciado = True
            self.aruco.set_target_id(
                aruco_id, M.ARUCO_TAMANOS_M[aruco_id])
            # IMPORTANTE: NO activar self.detector aquí. El Bebop tarda ~6 s
            # en mover el gimbal; activarla antes mete ruido al tracker
            # (detecciones con gimbal arriba y durante la rotación).
            # Se activa al final de la fase "estabilizar".
            self._aha_fase = "subir"
            self._aha_frames_det = 0
            self._aha_yaw_iniciado = False

        # --- Fase 0: subir a altura de misión ---
        if self._aha_fase == "subir":
            h = dron.altura_estimada()
            if h >= altura or self.transcurrido > M.T_SUBIDA_MAX_AVANZAR_HACIA_ARUCO:
                dron.detener()
                dron.gimbal_abajo()
                self._aha_fase = "estabilizar"
                self.t_estado = time.time()
                self.mensaje = f"Altura {h:.2f}m alcanzada; bajando gimbal..."
            else:
                dron.mover(arriba=M.V_SUBIDA_AVANZAR_HACIA_ARUCO)
                self.mensaje = (f"Subiendo {h:.2f}/{altura:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_AVANZAR_HACIA_ARUCO:.1f}s")
            return

        # --- Fase 0.b: esperar gimbal + estabilizar dron, Y activar detección ---
        if self._aha_fase == "estabilizar":
            dron.detener()
            t_settle = params.get("t_gimbal_settle", M.T_GIMBAL_SETTLE)
            self.mensaje = (f"Esperando gimbal {self.transcurrido:.1f}/"
                            f"{t_settle:.1f}s")
            if self.transcurrido >= t_settle:
                # AHORA sí: gimbal en posición, arrancar detección limpia
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self._aha_frames_det = 0
                self._aha_fase = "avanzar"
                self.t_estado = time.time()
                self.mensaje = "Gimbal listo; avanzando"
            return



        # --- Fase 1: avanzar recto hasta confirmar ArUco ---
        if self._aha_fase == "avanzar":
            if data and data["detected"]:
                self._aha_frames_det += 1
                dron.detener()
                self.mensaje = (
                    f"ArUco visto {self._aha_frames_det}/"
                    f"{M.FRAMES_AVANZAR_HACIA_ARUCO_CONFIRMADO}  "
                    f"z={data['z']:.2f}m")
                if self._aha_frames_det >= M.FRAMES_AVANZAR_HACIA_ARUCO_CONFIRMADO:
                    self._aha_frames_det = 0
                    self._aha_fase = "girar"
                    self._aha_yaw_iniciado = False
                    self.t_estado = time.time()
                    self.mensaje = "ArUco confirmado; girando"
            else:
                self._aha_frames_det = 0
                if self.transcurrido > M.T_MAX_AVANZAR_HACIA_ARUCO:
                    dron.detener()
                    self.detector = None
                    self._aha_fase = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = ("AVANZAR_HACIA_ARUCO: timeout sin ArUco; "
                                    "hover final")
                else:
                    if direccion == "atras":
                        dron.mover(adelante=-M.V_AVANZAR_HACIA_ARUCO)
                    elif direccion == "derecha":
                        dron.mover(derecha=M.V_AVANZAR_HACIA_ARUCO)
                    elif direccion == "izquierda":
                        dron.mover(derecha=-M.V_AVANZAR_HACIA_ARUCO)
                    else:  # "adelante"
                        dron.mover(adelante=M.V_AVANZAR_HACIA_ARUCO)
                    self.mensaje = (
                        f"Moviendo ({direccion}) hacia ArUco "
                        f"{self.transcurrido:.1f}/"
                        f"{M.T_MAX_AVANZAR_HACIA_ARUCO:.1f}s")
            return

        # --- Fase 2: girar ---
        if self._aha_fase == "girar":
            # modo "aruco": fija el heading con el angulo del marcador (patron
            # de _h_aruco_alinear); si no lo ve, espera hasta timeout.
            if modo_giro == "aruco":
                if not self._aha_yaw_iniciado:
                    if not (data and data["detected"]):
                        dron.detener()
                        self.mensaje = "Girando: esperando ArUco..."
                        if self.transcurrido > M.T_GIRO_AVANZAR_HACIA_ARUCO:
                            dron.detener()
                            self.detector = None
                            self.aviso("sin ArUco para girar; saltando giro")
                            self._aha_fase = "esperar"
                            self.t_estado = time.time()
                        return
                    err = normaliza_angulo(
                        data["angulo"] - M.ANGULO_OBJETIVO_ARUCO)
                    if M.INVERTIR_GIRO_ARUCO:
                        err = -err
                    dron.iniciar_giro(err)
                    self._aha_yaw_iniciado = True
                    self.mensaje = f"Giro con ArUco: {err:+.1f}deg"

            # modo "heading": giro puro por brujula
            else:
                if not self._aha_yaw_iniciado:
                    dron.iniciar_giro(grados)
                    self._aha_yaw_iniciado = True
                    self.t_estado = time.time()
                    self.mensaje = f"Giro por brujula: {grados:+.0f}deg"

            terminado, err = dron.paso_giro()
            if terminado:
                dron.detener()
                self.detector = None
                self._aha_fase = "esperar"
                self.t_estado = time.time()
                self.mensaje = "Giro completado; hover final"
            elif self.transcurrido > M.T_GIRO_AVANZAR_HACIA_ARUCO:
                dron.detener()
                self.detector = None
                self.aviso(f"giro no cerro (err={err:+.1f}); sigo")
                self._aha_fase = "esperar"
                self.t_estado = time.time()
                self.mensaje = "Giro con timeout; hover final"
            else:
                self.mensaje = f"Girando  err={err:+.1f}deg"
            return

        # --- Fase 3: hover final antes de pasar al siguiente paso ---
        if self._aha_fase == "esperar":
            dron.detener()
            self.mensaje = (f"Hover final "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_AVANZAR_HACIA_ARUCO:.1f}s")
            if self.transcurrido > M.T_ESPERA_AVANZAR_HACIA_ARUCO:
                self._avanzar_paso("Hover final completado")
            return

    def _h_movimiento_cuarto_oscuro(self, data):
        """Entra al cuarto, hace N poses de gimbal, sale del cuarto.

        Sub-fases:
            plan_entrada -> gimbal_pose <-> esperar -> plan_salida
            -> _avanzar_paso()

        Tanto la entrada como la salida usan el mismo motor de impulsos:
        una lista de ("direccion", n_impulsos), ejecutada en orden, con
        V_SALIDA_CUARTO_OSCURO de stick y T_IMPULSO_CUARTO_OSCURO por impulso.

        params:
            plan_entrada   lista de bloques (default M.PLAN_ENTRADA_CUARTO_OSCURO)
            plan_salida    lista de bloques (default M.PLAN_SALIDA_CUARTO_OSCURO)
            v              stick de los impulsos (default M.V_SALIDA_CUARTO_OSCURO)
            t_impulso      s por impulso (default M.T_IMPULSO_CUARTO_OSCURO)
            gimbal_poses   lista de (pitch, yaw)
            t_espera_pose  s mirando cada pose
            t_gimbal_pose  s para que el gimbal llegue
            detectar_bebes si True, activa el detector de bebes durante el paso
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params if self.paso_actual else {}

        poses        = params.get("gimbal_poses", M.GIMBAL_CUARTO_OSCURO_POSES)
        t_espera     = params.get("t_espera_pose", M.T_ESPERA_POSE_CUARTO_OSCURO)
        t_gimbal     = params.get("t_gimbal_pose", M.T_GIMBAL_POSE_CUARTO_OSCURO)
        plan_entrada = params.get("plan_entrada", M.PLAN_ENTRADA_CUARTO_OSCURO)
        plan_salida  = params.get("plan_salida",  M.PLAN_SALIDA_CUARTO_OSCURO)
        v            = params.get("v", M.V_SALIDA_CUARTO_OSCURO)
        t_imp        = params.get("t_impulso", M.T_IMPULSO_CUARTO_OSCURO)
        detectar_bebes = params.get("detectar_bebes", False)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_cuarto = "plan_entrada"
            self._pose_idx = 0
            self._plan_idx = 0
            self._plan_impulso = 0
            self._t_inicio_fase = time.time()
            self.t_estado = time.time()
            if detectar_bebes:
                self.bebes.reiniciar()
                self.detector = "bebes"

        # --- Sub-fase 0: plan de entrada ---
        if self._fase_cuarto == "plan_entrada":
            if self._paso_plan_impulsos(dron, plan_entrada, v, t_imp, "entrada"):
                self._fase_cuarto = "gimbal_pose"
                self._pose_idx = 0
                self._plan_idx = 0
                self._plan_impulso = 0
                self._t_inicio_fase = time.time()
                if poses:
                    pitch, yaw = poses[0]
                    dron.gimbal_pitch_yaw(float(pitch), float(yaw))
                self.t_estado = time.time()
                self.mensaje = "Cuarto oscuro: orientando gimbal"

        # --- Sub-fase 1: mover gimbal a la pose actual ---
        elif self._fase_cuarto == "gimbal_pose":
            dron.detener()
            if not poses:
                self._fase_cuarto = "plan_salida"
                self._plan_idx = 0
                self._plan_impulso = 0
                self._t_inicio_fase = time.time()
                self.mensaje = "Sin poses; saliendo"
            else:
                p = poses[self._pose_idx]
                self.mensaje = (f"Cuarto oscuro: gimbal a "
                                f"(pitch={p[0]:.0f}, yaw={p[1]:.0f})  "
                                f"{time.time()-self._t_inicio_fase:.1f}/"
                                f"{t_gimbal:.1f}s")
                if time.time() - self._t_inicio_fase >= t_gimbal:
                    self._fase_cuarto = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = "Cuarto oscuro: observando..."

        # --- Sub-fase 2: esperar t_espera s quieto en cada pose ---
        elif self._fase_cuarto == "esperar":
            dron.detener()
            self.mensaje = (f"Cuarto oscuro: pose {self._pose_idx+1}/"
                            f"{len(poses)}  {self.transcurrido:.1f}/"
                            f"{t_espera:.1f}s")
            if self.transcurrido >= t_espera:
                self._pose_idx += 1
                if self._pose_idx < len(poses):
                    pitch, yaw = poses[self._pose_idx]
                    dron.gimbal_pitch_yaw(float(pitch), float(yaw))
                    self._fase_cuarto = "gimbal_pose"
                    self._t_inicio_fase = time.time()
                    self.t_estado = time.time()
                else:
                    self._fase_cuarto = "plan_salida"
                    self._plan_idx = 0
                    self._plan_impulso = 0
                    self._t_inicio_fase = time.time()
                    self.mensaje = "Poses completadas; saliendo"

        # --- Sub-fase 3: plan de salida ---
        elif self._fase_cuarto == "plan_salida":
            if self._paso_plan_impulsos(dron, plan_salida, v, t_imp, "salida"):
                self.detector = None
                self._avanzar_paso("Cuarto oscuro completado")
                return   # <-- ya no tocamos self.mensaje despues

        # --- Anexo unico del contador de bebes al final del tick ---
        if detectar_bebes and data and "total" in data:
            self.mensaje += f"  BEBES={data['total']}"
            

    def _paso_plan_impulsos(self, dron, plan, v, t_imp, etiqueta):
        """Avanza un tick dentro del plan actual. Devuelve True si termino.

        El estado del plan vive en self._plan_idx / self._plan_impulso /
        self._t_inicio_fase. Llamar desde una sola sub-fase a la vez, y
        resetear esos tres campos cada vez que se cambia de plan.
        """
        # Fin del plan
        if self._plan_idx >= len(plan):
            dron.detener()
            return True

        direccion, total = plan[self._plan_idx]
        dt = time.time() - self._t_inicio_fase

        # En mitad de un impulso
        if dt < t_imp:
            if direccion == "atras":
                dron.mover(adelante=-v)
            elif direccion == "adelante":
                dron.mover(adelante=v)
            elif direccion == "derecha":
                dron.mover(derecha=v)
            elif direccion == "izquierda":
                dron.mover(derecha=-v)
            self.mensaje = (f"Cuarto oscuro [{etiqueta}]: {direccion} "
                            f"{self._plan_impulso+1}/{total}  "
                            f"{dt:.1f}/{t_imp:.1f}s")
            return False

        # Fin de un impulso: siguiente
        dron.detener()
        self._plan_impulso += 1
        if self._plan_impulso >= total:
            self._plan_idx += 1
            self._plan_impulso = 0
        self._t_inicio_fase = time.time()
        return False

   
    def _h_obstaculos_solo(self, data):
        """Mision OBSTACULOS (tecla o).

        Fase 1: sube, gimbal al frente, avanza lateral DERECHA buscando la
                ventana azul, la centra y la mantiene un momento.
        Fase 2: navegacion tras cruzarla:
                avanzar 0.90m -> subir a 1.50m -> avanzar 0.90m
                -> descender lento con vision de barras azules
                -> al ver la barra, centrarla (centrado_barras)
                -> avanzar 2.40m -> salir a la derecha -> aterrizar.

        Sub-fases:
            subir | gimbal | buscar | centrar | esperar
            | avanzar_090 | subir_alt | avanzar_090_b
            | bajar_barras | buscar_barra | centrar_barra | esperar_barra
            | avanzar_240 | salir_derecha
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params if self.paso_actual else {}
        colores = params.get("colores", M.COLORES_VENTANA_AZUL)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_obst = "subir"
            self._frames_obst_detectado = 0
            self._colores_obst = colores

        fase = self._fase_obst

        # --- Sub-fase: subir a altura de mision ---
        if fase == "subir":
            h = dron.altura_estimada()
            if (h >= M.ALTURA_OBSTACULOS_M
                    or self.transcurrido > M.T_SUBIDA_MAX_CAJAS):
                dron.detener()
                self._fase_obst = "estabilizar"
                self.t_estado = time.time()
                self.mensaje = "Subida completa; estabilizando"
            else:
                dron.mover(arriba=M.V_SUBIDA_OBSTACULOS)
                self.mensaje = (f"Subiendo {h:.2f}/"
                                f"{M.ALTURA_OBSTACULOS_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_CAJAS:.0f}s")

        elif fase == "estabilizar":                # <-- nuevo bloque
            dron.detener()
            t_estab = params.get("t_estabilizar", M.T_ESTABILIZAR_POST_SUBIDA)
            self.mensaje = (f"Estabilizando {self.transcurrido:.1f}/"
                            f"{t_estab:.1f}s")
            if self.transcurrido > t_estab:
                self._fase_obst = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Gimbal al frente..."

        # --- Sub-fase: gimbal al frente ---
        elif fase == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_frente()
            dron.detener()
            self.mensaje = "Gimbal al frente..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "ventana"
                self._frames_obst_detectado = 0
                self._fase_obst = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Avanzando a la derecha buscando ventana azul..."

        # --- Sub-fase: buscar ventana (avance lateral derecha) ---
        elif fase == "buscar":
            if data and data["detected"]:
                self._frames_obst_detectado += 1
                dron.detener()
                self.mensaje = (f"Ventana {data.get('color','?')} vista "
                                f"{self._frames_obst_detectado}/"
                                f"{M.FRAMES_VENTANA_AZUL_CONFIRMADO}  "
                                f"err=({data['error_x']:+d},"
                                f"{data['error_y']:+d})")
                if (self._frames_obst_detectado
                        >= M.FRAMES_VENTANA_AZUL_CONFIRMADO):
                    self._frames_obst_detectado = 0
                    self.frames_centrado = 0
                    self._fase_obst = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Ventana azul confirmada; centrando"
            else:
                self._frames_obst_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_VENTANA_AZUL:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("Ventana azul no encontrada; aterrizando")
                else:
                    dron.mover(derecha=M.V_BUSQUEDA_VENTANA_AZUL)
                    self.mensaje = (f"Buscando ventana azul a la derecha "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_VENTANA_AZUL:.0f}s")

        # --- Sub-fase: centrar ventana ---
        elif fase == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_obst = "buscar"
                self.t_estado = time.time()
                self._frames_obst_detectado = 0
                self.mensaje = "Ventana perdida; volviendo a buscar"
            else:
                derecha, arriba, ok = self.centrado_frente(data)
                dron.mover(derecha=derecha, arriba=arriba)
                self.mensaje = (f"Centrando ventana azul  "
                                f"err=({data['error_x']},"
                                f"{data['error_y']})")
                if self.confirmar_centrado(ok):
                    self._fase_obst = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrada; manteniendo posicion..."
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    self.detector = None
                    self._avanzar_paso("Timeout centrando ventana; aterrizando")

        # --- Sub-fase: mantener centrado N segundos ---
        elif fase == "esperar":
            if data and data["detected"]:
                derecha, arriba, _ = self.centrado_frente(data)
                dron.mover(derecha=derecha, arriba=arriba)
            else:
                dron.detener()
            self.mensaje = (f"Ventana centrada "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CENTRADO_VENTANA_AZUL:.1f}s")
            if self.transcurrido > M.T_ESPERA_CENTRADO_VENTANA_AZUL:
                dron.detener()
                self.detector = None
                self._fase_obst = "avanzar_090"
                self.t_estado = time.time()
                self.mensaje = "Ventana centrada; avanzando 0.90m"

        # --- Sub-fase: avanzar 0.90m (stick 0.05) ---
        elif fase == "avanzar_090":
            if self.transcurrido < M.T_OBST_AVANCE_090:
                dron.mover(adelante=M.V_OBST_AVANCE_FINO)
                self.mensaje = (f"Avanzando 0.90m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_OBST_AVANCE_090:.1f}s")
            else:
                dron.detener()
                self._fase_obst = "subir_alt"
                self.t_estado = time.time()
                self.mensaje = "Subiendo a 1.50m..."

        # --- Sub-fase: subir a 1.50m ---
        elif fase == "subir_alt":
            h = dron.altura_estimada()
            if (h >= M.ALTURA_OBSTACULOS_ALT_M
                    or self.transcurrido > M.T_SUBIDA_OBST_ALT_MAX):
                dron.detener()
                self._fase_obst = "avanzar_090_b"
                self.t_estado = time.time()
                self.mensaje = "Altura alcanzada; avanzando 0.90m"
            else:
                dron.mover(arriba=M.V_SUBIDA_OBST_ALT)
                self.mensaje = (f"Subiendo {h:.2f}/"
                                f"{M.ALTURA_OBSTACULOS_ALT_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_OBST_ALT_MAX:.0f}s")

        # --- Sub-fase: avanzar 0.90m (segunda vez) ---
        elif fase == "avanzar_090_b":
            if self.transcurrido < M.T_OBST_AVANCE_090:
                dron.mover(adelante=M.V_OBST_AVANCE_FINO)
                self.mensaje = (f"Avanzando 0.90m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_OBST_AVANCE_090:.1f}s")
            else:
                dron.detener()
                self._fase_obst = "bajar_barras"
                self.t_estado = time.time()
                self.mensaje = "Bajando lento y buscando barra azul..."

        # --- Sub-fase: bajar lento con vision de barras azules activa ---
        elif fase == "bajar_barras":
            if self.detector != "barras":
                self.detector = "barras"

            if data and data["detected"]:
                self._frames_obst_detectado += 1
                dron.detener()
                self.mensaje = (f"Barra {data.get('color','?')} vista "
                                f"{self._frames_obst_detectado}/"
                                f"{M.FRAMES_BARRA_AZUL_OBST_CONFIRMADO}  "
                                f"ajuste={data['ajuste_px']:+.0f}px")
                if (self._frames_obst_detectado
                        >= M.FRAMES_BARRA_AZUL_OBST_CONFIRMADO):
                    self._frames_obst_detectado = 0
                    self.frames_centrado = 0
                    self._fase_obst = "centrar_barra"
                    self.t_estado = time.time()
                    self.mensaje = "Barra azul confirmada; centrando"
            else:
                self._frames_obst_detectado = 0
                if self.transcurrido > M.T_DESCENSO_OBST_BARRAS:
                    dron.detener()
                    self._fase_obst = "buscar_barra"
                    self.t_estado = time.time()
                    self.mensaje = "Sin barra tras descenso; buscando en hover"
                else:
                    dron.mover(arriba=-M.V_DESCENSO_OBST_BARRAS)
                    self.mensaje = (f"Bajando lento buscando barra azul "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_DESCENSO_OBST_BARRAS:.1f}s  "
                                    f"h~{dron.altura_estimada():.2f}m")

        # --- Sub-fase: buscar barra azul (fallback: hover en el sitio) ---
        elif fase == "buscar_barra":
            dron.detener()
            if data and data["detected"]:
                self._frames_obst_detectado += 1
                self.mensaje = (f"Barra {data.get('color','?')} vista "
                                f"{self._frames_obst_detectado}/"
                                f"{M.FRAMES_BARRA_AZUL_OBST_CONFIRMADO}")
                if (self._frames_obst_detectado
                        >= M.FRAMES_BARRA_AZUL_OBST_CONFIRMADO):
                    self._frames_obst_detectado = 0
                    self.frames_centrado = 0
                    self._fase_obst = "centrar_barra"
                    self.t_estado = time.time()
                    self.mensaje = "Barra azul confirmada; centrando"
            else:
                self._frames_obst_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_BARRA_AZUL_OBST:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("Barra azul no encontrada; aterrizando")
                else:
                    self.mensaje = (f"Buscando barra azul "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_BARRA_AZUL_OBST:.0f}s")

        # --- Sub-fase: centrar barra azul (usa centrado_barras) ---
        elif fase == "centrar_barra":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_obst = "buscar_barra"
                self.t_estado = time.time()
                self._frames_obst_detectado = 0
                self.mensaje = "Barra perdida; volviendo a buscar"
            else:
                derecha, arriba, ok = self.centrado_barras(data)
                dron.mover(derecha=derecha, arriba=arriba)
                self.mensaje = (f"Centrando barra {data.get('accion','?')}  "
                                f"ajuste={data['ajuste_px']:+.0f}px  "
                                f"err_x={data['error_x']:+d}")
                if self.confirmar_centrado(ok):
                    self._fase_obst = "esperar_barra"
                    self.t_estado = time.time()
                    self.mensaje = "Barra centrada; manteniendo..."
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    self.detector = None
                    self._avanzar_paso("Timeout centrando barra; aterrizando")

        # --- Sub-fase: esperar tras centrar barra ---
        elif fase == "esperar_barra":
            if data and data["detected"]:
                derecha, arriba, _ = self.centrado_barras(data)
                dron.mover(derecha=derecha, arriba=arriba)
            else:
                dron.detener()
            self.mensaje = (f"Barra centrada {self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CENTRADO_BARRA_OBST:.1f}s")
            if self.transcurrido > M.T_ESPERA_CENTRADO_BARRA_OBST:
                dron.detener()
                self.detector = None
                self._fase_obst = "avanzar_240"
                self.t_estado = time.time()
                self.mensaje = "Avanzando 2.40m..."

        # --- Sub-fase: avanzar 2.40m ---
        elif fase == "avanzar_240":
            if self.transcurrido < M.T_OBST_AVANCE_240:
                dron.mover(adelante=M.V_OBST_AVANCE_FINO)
                self.mensaje = (f"Avanzando 2.40m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_OBST_AVANCE_240:.1f}s")
            else:
                dron.detener()
                self._fase_obst = "salir_derecha"
                self.t_estado = time.time()
                self.mensaje = "Saliendo a la derecha..."

        # --- Sub-fase: salir del circuito a la derecha ---
        elif fase == "salir_derecha":
            if self.transcurrido < M.T_OBST_SALIDA_DERECHA:
                dron.mover(derecha=M.V_OBST_SALIDA_DERECHA)
                self.mensaje = (f"Saliendo a la derecha "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_OBST_SALIDA_DERECHA:.1f}s")
            else:
                dron.detener()
                self._avanzar_paso("Obstaculos completados; aterrizando")

    def _h_esperar(self, data):
        """Hover quieto t segundos (params['t'], default T_ESPERA_ENTRE_PASOS).
        No toca detector ni gimbal. Solo estabiliza."""
        self.sticks_de_fase()
        dron = self.dron
        t = self.paso_actual.params.get("t", M.T_ESPERA_ENTRE_PASOS)
        dron.detener()
        self.mensaje = f"Esperando {self.transcurrido:.1f}/{t:.1f}s"
        if self.transcurrido >= t:
            self._avanzar_paso("Espera completada")
    
    # ================================================================
    # h — MISION CAJAS_BARRIDO - Tecla g
    # ================================================================

    def _h_cajas_barrido(self, data):
        """Mision CAJAS_BARRIDO (tecla g).

        Sub-fases:
            subir -> gimbal -> barrer -> centrar -> descender
                  -> centrar_final -> termico -> subir_vuelta
                  -> (barrer | ATERRIZAJE)

        Centrado propio del barrido (centrado_barr/confirmar_centrado_barr):
        KP mas suave, salida maxima mas baja y deadband mas ancho que
        el centrado generico, porque la caja vista desde el barrido es
        mas pequena, el detector es mas ruidoso, y con KP alto el dron
        oscila sobre el objetivo.

        El sensor termico exige dron quieto y centrado. centrar_final
        intenta lograrlo con centrado completo; si no lo logra por
        perdida o timeout, pasa a termico igual.

        Fin: cuando termina la secuencia completa O cuando
        _cajas_visitadas_barr >= N_CAJAS_OBJETIVO_BARRIDO.
        """
        self.sticks_de_fase()
        dron = self.dron
        centro_x = data.get("center_x", 0) if data else 0
        centro_y = data.get("center_y", 0) if data else 0

        objetivo = self._objetivo_barrido(data, centro_x, centro_y)

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_barr = "subir"
            self._cajas_visitadas_barr = 0
            self._barr_bloque_idx = 0
            self._barr_impulso_idx = 0
            self._barr_estado_impulso = "avanzando"
            self._barr_t_impulso_inicio = 0.0
            self._barr_frames_det = 0
            self._barr_skip_det = 0
            self._frames_caja_barr = 0
            self._descenso_barr_acum = 0.0
            self._t_prev_descenso_barr = time.time()
            self._baja_completada_barr = False

        # --- Sub-fase: subir a altura de barrido ---
        if self._fase_barr == "subir":
            h = dron.altura_estimada()
            if h >= M.ALTURA_BARRIDO_M or self.transcurrido > M.T_SUBIDA_MAX_BARRIDO:
                dron.detener()
                self._fase_barr = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Subida completa; bajando gimbal..."
            else:
                dron.mover(arriba=M.V_SUBIDA_BARRIDO)
                self.mensaje = (f"Subiendo {h:.2f}/{M.ALTURA_BARRIDO_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_BARRIDO:.0f}s")

        # --- Sub-fase: bajar gimbal ---
        elif self._fase_barr == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Bajando gimbal..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "caja"
                self._barr_bloque_idx = 0
                self._barr_impulso_idx = 0
                self._barr_estado_impulso = "avanzando"
                self._barr_t_impulso_inicio = time.time()
                self._barr_frames_det = 0
                self._barr_skip_det = 0
                self._fase_barr = "barrer"
                self.t_estado = time.time()
                self.mensaje = "Iniciando barrido..."

        # --- Sub-fase: barrer (impulsos con pausa de deteccion) ---
        elif self._fase_barr == "barrer":
            if self._barr_bloque_idx >= len(M.BARRIDO_BLOQUES):
                dron.detener()
                self.detector = None
                self._avanzar_paso(
                    f"Barrido completo; {self._cajas_visitadas_barr} "
                    f"cajas visitadas")
                return

            direccion, total_impulsos = M.BARRIDO_BLOQUES[self._barr_bloque_idx]

            if self._barr_estado_impulso == "avanzando":
                ahora = time.time()
                dt = ahora - self._barr_t_impulso_inicio
                if dt < M.BARRIDO_T_IMPULSO_S:
                    if direccion == "adelante":
                        dron.mover(adelante=M.BARRIDO_V_AVANCE)
                    elif direccion == "derecha":
                        dron.mover(derecha=M.BARRIDO_V_LATERAL)
                    elif direccion == "izquierda":
                        dron.mover(derecha=-M.BARRIDO_V_LATERAL)
                    skip_txt = (f"  skip={self._barr_skip_det}"
                                if self._barr_skip_det > 0 else "")
                    self.mensaje = (
                        f"Barrido {direccion} "
                        f"{self._barr_impulso_idx + 1}/{total_impulsos}  "
                        f"{dt:.2f}/{M.BARRIDO_T_IMPULSO_S:.2f}s"
                        f"{skip_txt}")
                else:
                    dron.detener()
                    self._barr_estado_impulso = "pausa"
                    self._barr_t_impulso_inicio = time.time()
                    self._barr_frames_det = 0
                    self.mensaje = "Pausa de deteccion..."

            elif self._barr_estado_impulso == "pausa":
                dron.detener()
                ahora = time.time()
                dt = ahora - self._barr_t_impulso_inicio

                if self._barr_skip_det > 0:
                    self._barr_frames_det = 0
                    self.mensaje = (f"Skip deteccion "
                                    f"({self._barr_skip_det} restantes)  "
                                    f"{dt:.2f}/{M.BARRIDO_T_PAUSA_S:.2f}s")
                elif objetivo is not None:
                    self._barr_frames_det += 1
                    if self._barr_frames_det >= M.BARRIDO_FRAMES_CONFIRMADO:
                        self._barr_frames_det = 0
                        self.frames_centrado = 0
                        self._fase_barr = "centrar"
                        self.t_estado = time.time()
                        self.mensaje = "Caja confirmada; centrando..."
                        return
                    self.mensaje = (f"Caja vista {self._barr_frames_det}/"
                                    f"{M.BARRIDO_FRAMES_CONFIRMADO}  "
                                    f"area={objetivo['area']:.0f}")
                else:
                    self._barr_frames_det = 0
                    self.mensaje = (f"Pausa deteccion {dt:.2f}/"
                                    f"{M.BARRIDO_T_PAUSA_S:.2f}s  "
                                    f"bloque {self._barr_bloque_idx + 1}/"
                                    f"{len(M.BARRIDO_BLOQUES)}  "
                                    f"impulso {self._barr_impulso_idx + 1}/"
                                    f"{total_impulsos}")

                if dt >= M.BARRIDO_T_PAUSA_S:
                    if self._barr_skip_det > 0:
                        self._barr_skip_det -= 1
                    self._barr_impulso_idx += 1
                    if self._barr_impulso_idx >= total_impulsos:
                        self._barr_bloque_idx += 1
                        self._barr_impulso_idx = 0
                    self._barr_estado_impulso = "avanzando"
                    self._barr_t_impulso_inicio = time.time()
                    self.mensaje = "Siguiente impulso..."

        # --- Sub-fase: centrar la caja ---
        elif self._fase_barr == "centrar":
            if objetivo is None:
                dron.detener()
                self._frames_caja_barr = 0
                self._fase_barr = "recuperar"
                self.t_estado = time.time()
                self.mensaje = "Caja perdida; buscando..."
            else:
                adelante, derecha, ok = self.centrado_barr(objetivo)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrando  err=({objetivo['error_x']},"
                                f"{objetivo['error_y']})  "
                                f"area={objetivo['area']:.0f}")
                if self.confirmar_centrado_barr(ok):
                    dron.detener()
                    self._descenso_barr_acum = 0.0
                    self._t_prev_descenso_barr = time.time()
                    self._baja_completada_barr = False
                    self._fase_barr = "descender"
                    self.t_estado = time.time()
                    self.mensaje = "Caja centrada; descendiendo"
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    dron.detener()
                    self._fase_barr = "recuperar"
                    self.t_estado = time.time()
                    self.mensaje = "Timeout centrando; buscando..."

        # --- Sub-fase: recuperar (hover buscando la caja) ---
        elif self._fase_barr == "recuperar":
            dron.detener()
            if objetivo is not None:
                self._frames_caja_barr += 1
                self.mensaje = (f"Recuperando {self._frames_caja_barr}/"
                                f"{M.BARRIDO_FRAMES_CAJA}  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_RECUPERAR_CAJA_CAJAS:.1f}s")
                if self._frames_caja_barr >= M.BARRIDO_FRAMES_CAJA:
                    self._frames_caja_barr = 0
                    self.frames_centrado = 0
                    self._fase_barr = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Caja recuperada; centrando"
            else:
                self._frames_caja_barr = 0
                if self.transcurrido > M.T_RECUPERAR_CAJA_CAJAS:
                    self._barr_bloque_idx = 0
                    self._barr_impulso_idx = 0
                    self._barr_estado_impulso = "avanzando"
                    self._barr_t_impulso_inicio = time.time()
                    self._barr_frames_det = 0
                    self._barr_skip_det = 0
                    self._fase_barr = "barrer"
                    self.t_estado = time.time()
                    self.mensaje = "Caja no recuperada; reiniciando barrido"
                else:
                    self.mensaje = (f"Caja perdida - hover "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_RECUPERAR_CAJA_CAJAS:.1f}s")

        # --- Sub-fase: descender sobre la caja ---
        elif self._fase_barr == "descender":
            ahora = time.time()
            dt = min(ahora - self._t_prev_descenso_barr, 0.2)
            self._t_prev_descenso_barr = ahora

            if objetivo is not None:
                adelante, derecha, _ = self.centrado_barr(objetivo)
                dron.mover(adelante=adelante, derecha=derecha,
                           arriba=-M.V_DESCENSO_BARRIDO)
                self._descenso_barr_acum += dt
                self.mensaje = (f"Descendiendo {self._descenso_barr_acum:.1f}/"
                                f"{M.T_DESCENSO_BARRIDO:.1f}s  "
                                f"h~{dron.altura_estimada():.2f}m")
            else:
                dron.detener()
                self.mensaje = "Caja perdida - descenso en pausa"

            if self._descenso_barr_acum >= M.T_DESCENSO_BARRIDO:
                dron.detener()
                self._baja_completada_barr = True
                self.frames_centrado = 0
                self._fase_barr = "centrar_final"
                self.t_estado = time.time()
                self.mensaje = "Descenso completo; centrado final"
            elif self.transcurrido > M.TIMEOUT_DESCENSO_BARRIDO:
                dron.detener()
                self._baja_completada_barr = False
                self._fase_barr = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Timeout descendiendo; subiendo"

        # --- Sub-fase: centrado final antes del sensor termico ---
        elif self._fase_barr == "centrar_final":
            if objetivo is None:
                dron.detener()
                if self.transcurrido > M.T_RECUPERAR_CAJA_CAJAS:
                    self._fase_barr = "termico"
                    self.t_estado = time.time()
                    self.mensaje = "Sin deteccion; pasando a termico"
                else:
                    self.mensaje = (f"Centrado final: sin deteccion "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_RECUPERAR_CAJA_CAJAS:.1f}s")
            else:
                adelante, derecha, ok = self.centrado_barr(objetivo)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrado final  "
                                f"err=({objetivo['error_x']},"
                                f"{objetivo['error_y']})  "
                                f"area={objetivo['area']:.0f}")
                if self.confirmar_centrado_barr(ok):
                    dron.detener()
                    print(f"[BARRIDO] Centrado final OK: err=("
                          f"{objetivo['error_x']},{objetivo['error_y']})")
                    self._fase_barr = "termico"
                    self.t_estado = time.time()
                    self.mensaje = "Centrado; iniciando sensor termico"
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    dron.detener()
                    self._fase_barr = "termico"
                    self.t_estado = time.time()
                    self.mensaje = ("Timeout centrado; "
                                    "pasando a termico igual")

        # --- Sub-fase: esperar sensor termico (externo) ---
        elif self._fase_barr == "termico":
            if objetivo is not None:
                ex = objetivo["error_x"]
                if abs(ex) >= M.BARRIDO_DEADBAND_PX:
                    _, derecha, _ = self.centrado_barr(objetivo)
                    dron.mover(derecha=derecha)
                else:
                    dron.detener()
            else:
                dron.detener()
            self.mensaje = (f"Sensor termico "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_TERMICO_S:.1f}s")
            if self.transcurrido > M.T_TERMICO_S:
                dron.detener()
                self._fase_barr = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Lectura tomada; subiendo"

        # --- Sub-fase: subir tras visitar ---
        elif self._fase_barr == "subir_vuelta":
            h = dron.altura_estimada()
            if h >= M.ALTURA_BARRIDO_M or self.transcurrido > M.T_SUBIDA_MAX_BARRIDO:
                dron.detener()
                if self._baja_completada_barr:
                    self._cajas_visitadas_barr += 1

                if self._cajas_visitadas_barr >= M.N_CAJAS_OBJETIVO_BARRIDO:
                    self.detector = None
                    self._avanzar_paso(
                        f"Todas las cajas visitadas "
                        f"({self._cajas_visitadas_barr})")
                else:
                    self._barr_bloque_idx = 0
                    self._barr_impulso_idx = 0
                    self._barr_estado_impulso = "avanzando"
                    self._barr_t_impulso_inicio = time.time()
                    self._barr_frames_det = 0
                    self._barr_skip_det = (M.BARRIDO_IMPULSOS_SKIP_DET
                                           if self._baja_completada_barr
                                           else 0)
                    self._fase_barr = "barrer"
                    self.t_estado = time.time()
                    self.mensaje = (f"Caja {self._cajas_visitadas_barr}/"
                                    f"{M.N_CAJAS_OBJETIVO_BARRIDO} visitada; "
                                    f"reiniciando barrido")
            else:
                dron.mover(arriba=M.V_SUBIDA_BARRIDO)
                self.mensaje = (f"Subiendo {h:.2f}/"
                                f"{M.ALTURA_BARRIDO_M:.2f}m")



    # ================================================================
    # HANDLERS — MISION ARUCO - Tecla 5
    # ================================================================

    def _h_aruco_solo(self, data):
        """Mision ArUco completa en un solo estado, con sub-fases internas.

        Sub-fases: subir -> gimbal -> buscar -> centrar -> (avanza paso).
        Al terminar, _avanzar_paso() manda a ATERRIZAJE (es el unico paso
        de MISION_ARUCO, asi que el motor cierra la mision).
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_aruco = "subir"
            self._frames_aruco_detectado = 0

        # --- Sub-fase: subir por tiempo fijo ---
        if self._fase_aruco == "subir":
            if self.transcurrido < M.T_SUBIDA_ARUCO:
                dron.mover(arriba=M.V_SUBIDA_ARUCO)
                self.mensaje = (f"Subiendo {self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_ARUCO:.1f}s  "
                                f"h~{dron.altura_estimada():.2f}m")
            else:
                dron.detener()
                self._fase_aruco = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Bajando gimbal..."

        # --- Sub-fase: bajar gimbal (esperar T_GIMBAL) ---
        elif self._fase_aruco == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Bajando gimbal..."
            if self.transcurrido > M.T_GIMBAL:
                aruco_id = self.paso_actual.params.get("aruco_id", M.ARUCO_ID)
                self.aruco.set_target_id(aruco_id,
                                        M.ARUCO_TAMANOS_M[aruco_id])
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self._frames_aruco_detectado = 0
                self._fase_aruco = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando ArUco..."

        # --- Sub-fase: buscar quieto (dron parado, gimbal abajo) ---
        elif self._fase_aruco == "buscar":
            dron.detener()
            if data and data["detected"]:
                self._frames_aruco_detectado += 1
                self.mensaje = (f"ArUco visto {self._frames_aruco_detectado}/"
                                f"{M.FRAMES_ARUCO_CONFIRMADO}  "
                                f"z={data['z']:.2f}m  "
                                f"err=({data['error_x']:+d},"
                                f"{data['error_y']:+d})")
                if self._frames_aruco_detectado >= M.FRAMES_ARUCO_CONFIRMADO:
                    self._frames_aruco_detectado = 0
                    self.frames_centrado = 0
                    self._fase_aruco = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando ArUco..."
            else:
                self._frames_aruco_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_ARUCO:
                    self.detector = None
                    self._avanzar_paso("ArUco no encontrado; aterrizando")
                else:
                    self.mensaje = (f"Buscando ArUco {self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_ARUCO:.0f}s")

        # --- Sub-fase: centrar (proporcional sobre error en pixeles) ---
        elif self._fase_aruco == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                # Perdida momentanea: vuelve a buscar sin moverse.
                self._fase_aruco = "buscar"
                self.t_estado = time.time()
                self._frames_aruco_detectado = 0
                self.mensaje = "ArUco perdido; volviendo a buscar"
            else:
                adelante, derecha, ok = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrando ArUco z={data['z']:.2f}m "
                                f"err=({data['error_x']},{data['error_y']})")
                if self.confirmar_centrado(ok):
                    self.detector = None
                    self._avanzar_paso("Centrado; aterrizando")
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    self.detector = None
                    self._avanzar_paso("Timeout centrando; aterrizando")

    def _h_aruco_centrar(self, data):
        self.sticks_de_fase()
        dron = self.dron
        if not self._paso_iniciado:
            self._paso_iniciado = True
            aruco_id = self.paso_actual.params.get("aruco_id", M.ARUCO_ID)
            self.aruco.set_target_id(aruco_id,
                        M.ARUCO_TAMANOS_M[aruco_id])
            self.detector = "aruco"
            self.aruco.reiniciar_tracking()
            self.frames_centrado = 0

        # Timeout global: se cumpla o no la deteccion.
        if self.transcurrido > M.TIMEOUT_CENTRADO:      # <-- NUEVO: antes de todo
            dron.detener()
            self.detector = None
            self._avanzar_paso("Timeout centrando ArUco")   # va al siguiente paso
            return

        if not (data and data["detected"]):
            dron.detener()
            self.mensaje = (f"Esperando ArUco para centrar "
                            f"{self.transcurrido:.1f}/"
                            f"{M.TIMEOUT_CENTRADO:.0f}s")
            return

        adelante, derecha, ok = self.centrado(data)
        dron.mover(adelante=adelante, derecha=derecha)
        self.mensaje = (f"Centrando ArUco z={data['z']:.2f}m "
                        f"err=({data['error_x']},{data['error_y']})")
        if self.confirmar_centrado(ok):
            dron.detener()
            self.detector = None
            self._avanzar_paso("Centrado sobre ArUco")

    # ================================================================
    # HANDLERS — MISION ARUCO ALINEAR - Tecla u
    # ================================================================

    def _h_aruco_alinear(self, data):
        """Sube, busca el ArUco avanzando lento, centra y gira hasta quedar
        paralelo a un eje del marcador.

        Sub-fases:
            subir -> gimbal -> buscar -> centrar -> alinear -> esperar
            -> ATERRIZAJE.

        - buscar: avanza lento; 3 frames seguidos con deteccion -> centrar.
          Si pasan TIMEOUT_BUSQUEDA_ARUCO -> ATERRIZAJE.
        - centrar: lazo proporcional (error_x lateral, error_y adelante).
          Al confirmar -> alinear. Si pierde el ArUco -> buscar.
        - alinear: la PRIMERA deteccion que llegue tras el centrado fija
          el heading objetivo a partir de 'angulo' del marcador
          (iniciar_giro(err)). A partir de ahi el giro lo cierra la
          brujula con paso_giro(), aunque el marcador se salga del frame.
          No es un lazo visual: la vision solo aporta el angulo inicial.
          Techo TIMEOUT_ALINEAR_ARUCO; si el compas esta perturbado en
          interior y no cierra, se abandona y aterriza.
          Si INVERTIR_GIRO_ARUCO es True, se niega el error antes de
          iniciar el giro (util si al probar en tierra el dron gira al
          lado contrario).
        - esperar: hover T_ESPERA_ALINEADO segundos y aterriza.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_aruco_alinear = "subir"
            self._frames_aruco_alinear_detectado = 0
            self._ultimo_stick_giro = 0.0
            self._t_ultimo_aruco_alinear = 0.0

        # --- Sub-fase: subir 3 s ---
        if self._fase_aruco_alinear == "subir":
            if self.transcurrido < M.T_SUBIDA_ARUCO:
                dron.mover(arriba=M.V_SUBIDA_ARUCO)
                self.mensaje = (f"Subiendo {self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_ARUCO:.1f}s  "
                                f"h~{dron.altura_estimada():.2f}m")
            else:
                dron.detener()
                self._fase_aruco_alinear = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Bajando gimbal..."

        # --- Sub-fase: gimbal abajo ---
        elif self._fase_aruco_alinear == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Bajando gimbal..."
            if self.transcurrido > M.T_GIMBAL:
                aruco_id = self.paso_actual.params.get("aruco_id", M.ARUCO_ID)
                self.aruco.set_target_id(aruco_id,
                                        M.ARUCO_TAMANOS_M[aruco_id])
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self._frames_aruco_alinear_detectado = 0
                self._fase_aruco_alinear = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando ArUco..."

        # --- Sub-fase: buscar avanzando lento ---
        elif self._fase_aruco_alinear == "buscar":
            if data and data["detected"]:
                self._frames_aruco_alinear_detectado += 1
                dron.detener()
                # Print de diagnostico: ver 'angulo' real al confirmar.
                print(f"[ARUCO_ALINEAR] detectado  angulo={data['angulo']:+.1f}  "
                      f"giro_sug={data['giro_sugerido']:+.1f}  "
                      f"target={M.ANGULO_OBJETIVO_ARUCO:+.1f}  "
                      f"z={data['z']:.2f}m")
                self.mensaje = (
                    f"ArUco visto {self._frames_aruco_alinear_detectado}/"
                    f"{M.FRAMES_ARUCO_CONFIRMADO}  "
                    f"z={data['z']:.2f}m  ang={data['angulo']:+.0f}")
                if (self._frames_aruco_alinear_detectado
                        >= M.FRAMES_ARUCO_CONFIRMADO):
                    self._frames_aruco_alinear_detectado = 0
                    self.frames_centrado = 0
                    self._yaw_aruco_iniciado = False
                    self._fase_aruco_alinear = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando ArUco..."
            else:
                self._frames_aruco_alinear_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_ARUCO:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("ArUco no encontrado; aterrizando")
                else:   
                    dron.mover(adelante=M.V_BUSQUEDA_ARUCO_ALINEAR)
                    self.mensaje = (f"Buscando ArUco {self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_ARUCO:.0f}s")


        # --- Sub-fase: centrar ---
        elif self._fase_aruco_alinear == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_aruco_alinear = "buscar"
                self.t_estado = time.time()
                self._frames_aruco_alinear_detectado = 0
                self.mensaje = "ArUco perdido; volviendo a buscar"
            else:
                adelante, derecha, ok = self.centrado(data)
                dron.mover(adelante=adelante, derecha=derecha)
                self.mensaje = (f"Centrando ArUco z={data['z']:.2f}m "
                                f"err=({data['error_x']},"
                                f"{data['error_y']})")
                if self.confirmar_centrado(ok):
                    dron.detener()
                    self._ultimo_stick_giro = 0.0
                    self._t_ultimo_aruco_alinear = time.time()
                    self._fase_aruco_alinear = "alinear"
                    self.t_estado = time.time()
                    self.mensaje = "Centrado; alineando"
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    dron.detener()
                    self.detector = None
                    self._avanzar_paso("Timeout centrando; aterrizando")

        # --- Sub-fase: alinear (giro solo con vision, sin brujula) ---
        elif self._fase_aruco_alinear == "alinear":
            # Fijar el heading objetivo UNA sola vez, con la primera
            # deteccion que llegue tras el centrado. A partir de ahi, el
            # giro lo cierra la brujula aunque el marcador se salga.
            if not self._yaw_aruco_iniciado:
                if not (data and data["detected"]):
                    dron.detener()
                    self.mensaje = "Alineando: esperando ArUco..."
                    if self.transcurrido > M.TIMEOUT_ALINEAR_ARUCO:
                        dron.detener()
                        self.detector = None
                        self._avanzar_paso("Sin ArUco para alinear; aterrizando")
                    return
                err = normaliza_angulo(
                    data["angulo"] - M.ANGULO_OBJETIVO_ARUCO)
                if M.INVERTIR_GIRO_ARUCO:
                    err = -err
                print(f"[ARUCO_ALINEAR] iniciar_giro({err:+.1f})  "
                      f"angulo={data['angulo']:+.1f}  "
                      f"target={M.ANGULO_OBJETIVO_ARUCO:+.1f}  "
                      f"heading_actual={self.dron.heading():+.1f}")
                self.dron.iniciar_giro(err)
                self._yaw_aruco_iniciado = True
                self.mensaje = f"Giro a eje X: {err:+.1f}deg"


            # Cerrar el giro con brujula. La vision ya no interviene.
            term, err_c = self.dron.paso_giro()
            if term:
                dron.detener()
                self._fase_aruco_alinear = "esperar"
                self.t_estado = time.time()
                self.mensaje = f"Alineado (err={err_c:+.1f}deg)"
            elif self.transcurrido > M.TIMEOUT_ALINEAR_ARUCO:
                dron.detener()
                self.detector = None
                self._avanzar_paso("Timeout alineando; aterrizando")
            else:
                self.mensaje = (f"Alineando a eje X  "
                                f"err={err_c:+.1f}deg")


        # --- Sub-fase: hover tras alinear ---
        elif self._fase_aruco_alinear == "esperar":
            dron.detener()
            self.mensaje = (f"Alineado, en hover "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_ALINEADO:.1f}s")
            if self.transcurrido > M.T_ESPERA_ALINEADO:
                self.detector = None
                self._avanzar_paso("Alineado; aterrizando")

    # ================================================================
    # HANDLERS — MISION ARUCO ATERRIZAR (plataforma movil) - Tecla l
    # ================================================================

    def _aa_vision(self, data):
        """Devuelve (visible, perdido).

        visible: hay deteccion en ESTE frame.
        perdido: lleva mas de T_TOLERANCIA_PERDIDA_AA sin verse. Un miss
        suelto del tracker de aruco.py no cuenta como perdida.
        Guarda la ultima z valida (la z sin deteccion vale 0.0 y no sirve).
        """
        ahora = time.time()
        visible = bool(data and data.get("detected"))
        if visible:
            self._aa_t_visto = ahora
            self._aa_z_ultimo = float(data["z"])
        perdido = (ahora - self._aa_t_visto) > M.T_TOLERANCIA_PERDIDA_AA
        return visible, perdido

    @staticmethod
    def _aa_p(err, kp, lim):
        """Proporcional con deadband y saturacion."""
        if abs(err) < M.DEADBAND_AA_PX:
            return 0.0
        return max(-lim, min(lim, kp * err))

    def _aa_terminar(self, motivo):
        """Sale del paso; _avanzar_paso lleva a ATERRIZAJE (Land)."""
        self.dron.detener()
        self.detector = None
        self._avanzar_paso(motivo)

    def _h_aruco_aterrizar(self, data):
        """Aterrizaje sobre plataforma con movimiento lateral lento.

        Simplificado: gimbal fijo abajo durante todo el descenso. La
        plataforma se mueve poco y despacio, asi que desde la altura
        inicial el marcador se mantiene en el FOV y no hace falta rampa
        de gimbal.

        Sub-fases:
            subir -> gimbal -> buscar -> descender -> (Land)
                                              ^
                                              |
                                 (perdida alta) recuperar

        - subir:     sube a ALTURA_AA_M.
        - gimbal:    fija gimbal abajo (-90).
        - buscar:    avance lento hasta confirmar FRAMES_AA_CONFIRMADO.
        - descender: centrado 2 ejes + stick vertical negativo.
                     z <= Z_ATERRIZAR_AA -> Land.
                     Perdida con z_ult <= Z_PERDIDA_ATERRIZA_AA -> Land.
                     Perdida alta -> recuperar (hover breve) -> Land.

        Techo global T_MAX_ARUCO_ATERRIZAR -> Land.
        """
        self.sticks_de_fase()
        dron = self.dron
        params = self.paso_actual.params

        if not self._paso_iniciado:
            self._paso_iniciado = True
            aruco_id = params.get("aruco_id", M.ARUCO_ID)
            self.aruco.set_target_id(
                aruco_id, M.ARUCO_TAMANOS_M[aruco_id])
            self._fase_aa = "subir"
            self._aa_t_visto = 0.0
            self._aa_z_ultimo = float("inf")
            self._aa_frames_det = 0
            self._aa_t_inicio = time.time()

        visible, perdido = self._aa_vision(data)

        if time.time() - self._aa_t_inicio > M.T_MAX_ARUCO_ATERRIZAR:
            self.aviso("ARUCO_ATERRIZAR: techo global agotado; Land")
            self._aa_terminar("Timeout global; aterrizando")
            return

        # --- Sub-fase: subir a altura inicial ---
        if self._fase_aa == "subir":
            h = dron.altura_estimada()
            if h >= M.ALTURA_AA_M or self.transcurrido > M.T_SUBIDA_MAX_AA:
                dron.detener()
                self._fase_aa = "gimbal"
                self.t_estado = time.time()
                self.mensaje = "Gimbal abajo..."
            else:
                dron.mover(arriba=M.V_SUBIDA_AA)
                self.mensaje = (f"Subiendo {h:.2f}/{M.ALTURA_AA_M:.2f}m  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_SUBIDA_MAX_AA:.0f}s")

        # --- Sub-fase: gimbal fijo abajo ---
        elif self._fase_aa == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Gimbal abajo..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self._aa_frames_det = 0
                self._fase_aa = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando plataforma..."

        # --- Sub-fase: buscar (avance lento hasta confirmar) ---
        elif self._fase_aa == "buscar":
            if visible:
                dron.detener()
                self._aa_frames_det += 1
                self.mensaje = (f"ArUco visto {self._aa_frames_det}/"
                                f"{M.FRAMES_AA_CONFIRMADO}  "
                                f"z={data['z']:.2f}m  "
                                f"err=({data['error_x']:+d},"
                                f"{data['error_y']:+d})")
                if self._aa_frames_det >= M.FRAMES_AA_CONFIRMADO:
                    self._aa_frames_det = 0
                    self._fase_aa = "descender"
                    self.t_estado = time.time()
                    self.mensaje = ("Plataforma confirmada; "
                                    "descendiendo centrado")
            else:
                self._aa_frames_det = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_AA:
                    self._aa_terminar("Plataforma no encontrada; aterrizando")
                else:
                    dron.mover(adelante=M.V_BUSQUEDA_AA)
                    self.mensaje = (f"Buscando plataforma "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_AA:.0f}s")

        # --- Sub-fase: descender centrando, Land por z ---
        elif self._fase_aa == "descender":
            if visible:
                z = float(data["z"])   # _aa_vision ya actualizo _aa_z_ultimo
                ex, ey = data["error_x"], data["error_y"]

                # 1) Ya a altura de aterrizaje -> Land
                if z <= M.Z_ATERRIZAR_AA:
                    self._aa_terminar(
                        f"z={z:.2f}m <= {M.Z_ATERRIZAR_AA:.2f}m; aterrizando")
                    return

                # 2) Centrar Y bajar a la vez
                adelante = self._aa_p(-ey, M.KP_AVANCE_AA,
                                      M.SALIDA_MAX_AVANCE_AA)
                derecha = self._aa_p(ex, M.KP_LATERAL_AA,
                                     M.SALIDA_MAX_LATERAL_AA)
                dron.mover(adelante=adelante, derecha=derecha,
                           arriba=-M.V_DESCENSO_AA)
                self.mensaje = (f"Descendiendo+centrando  z={z:.2f}/"
                                f"{M.Z_ATERRIZAR_AA:.2f}m  "
                                f"err=({ex:+d},{ey:+d})")

            elif not perdido:
                # Miss suelto del tracker: no bajamos a ciegas.
                dron.detener()
                self.mensaje = "Descenso: miss momentaneo"

            elif self._aa_z_ultimo <= M.Z_PERDIDA_ATERRIZA_AA:
                # Estabamos ya bajos: Land igual.
                self._aa_terminar(
                    f"ArUco perdido a z={self._aa_z_ultimo:.2f}m; aterrizando")

            else:
                # Perdida alta: hover breve; si no vuelve, Land.
                dron.detener()
                self._aa_frames_det = 0
                self._fase_aa = "recuperar"
                self.t_estado = time.time()
                self.mensaje = "ArUco perdido alto; esperando"

        # --- Sub-fase: recuperar (hover; si no vuelve, Land igual) ---
        elif self._fase_aa == "recuperar":
            dron.detener()
            if visible:
                self._aa_frames_det += 1
                if self._aa_frames_det >= M.FRAMES_AA_CONFIRMADO:
                    self._aa_frames_det = 0
                    self._fase_aa = "descender"
                    self.t_estado = time.time()
                    self.mensaje = "ArUco recuperado; descendiendo"
                    return
            else:
                self._aa_frames_det = 0
            if self.transcurrido > M.T_RECUPERAR_AA:
                self._aa_terminar("ArUco no recuperado; aterrizando igual")
            else:
                self.mensaje = (f"Esperando plataforma "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_RECUPERAR_AA:.1f}s  "
                                f"z_ult={self._aa_z_ultimo:.2f}m")

    # ================================================================
    # HANDLERS — MISION VENTANAS - Tecla w
    # ================================================================

    def _h_ventana_solo(self, data):
        """Mision VENTANA con sub-fases internas.

        Sub-fases: gimbal -> buscar -> centrar -> esperar -> (avanza paso).

        Centrado con gimbal AL FRENTE: error_x -> lateral, error_y ->
        vertical. Tras confirmar el centrado mantiene la posicion
        T_ESPERA_CENTRADO_VENTANA segundos (con el lazo de centrado
        activo) para que se pueda verificar en video; luego avanza paso.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_ventana = "gimbal"
            self._frames_ventana_detectado = 0

        # --- Sub-fase: gimbal al frente ---
        if self._fase_ventana == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_frente()
            dron.detener()
            self.mensaje = "Gimbal al frente..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "ventana"
                self._frames_ventana_detectado = 0
                self._fase_ventana = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando ventana..."

        # --- Sub-fase: buscar (quieto, esperando deteccion) ---
        elif self._fase_ventana == "buscar":
            dron.detener()
            if data and data["detected"]:
                self._frames_ventana_detectado += 1
                self.mensaje = (
                    f"Ventana vista {self._frames_ventana_detectado}/"
                    f"{M.FRAMES_VENTANA_CONFIRMADO}  "
                    f"err=({data['error_x']:+d},{data['error_y']:+d})")
                if self._frames_ventana_detectado >= M.FRAMES_VENTANA_CONFIRMADO:
                    self._frames_ventana_detectado = 0
                    self.frames_centrado = 0
                    self._fase_ventana = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando ventana..."
            else:
                self._frames_ventana_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_VENTANA:
                    self.detector = None
                    self._avanzar_paso("Ventana no encontrada; aterrizando")
                else:
                    self.mensaje = (f"Buscando ventana "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_VENTANA:.0f}s")

        # --- Sub-fase: centrar (lazo activo) ---
        elif self._fase_ventana == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_ventana = "buscar"
                self.t_estado = time.time()
                self._frames_ventana_detectado = 0
                self.mensaje = "Ventana perdida; volviendo a buscar"
            else:
                derecha, arriba, ok = self.centrado_frente(data)
                dron.mover(derecha=derecha, arriba=arriba)
                self.mensaje = (f"Centrando ventana  "
                                f"err=({data['error_x']},"
                                f"{data['error_y']})")
                if self.confirmar_centrado(ok):
                    self._fase_ventana = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrado; manteniendo posicion..."
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    self.detector = None
                    self._avanzar_paso("Timeout centrando ventana; aterrizando")

        # --- Sub-fase: mantener posicion N segundos ---
        elif self._fase_ventana == "esperar":
            if data and data["detected"]:
                derecha, arriba, _ = self.centrado_frente(data)
                dron.mover(derecha=derecha, arriba=arriba)
            else:
                dron.detener()
            self.mensaje = (f"Ventana centrada "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CENTRADO_VENTANA:.1f}s")
            if self.transcurrido > M.T_ESPERA_CENTRADO_VENTANA:
                dron.detener()
                self.detector = None
                self._avanzar_paso("Ventana centrada; aterrizando")


    # ================================================================
    # HANDLERS — MISIoN BARRAS - Teclas r (rojo) / j (verde) / k (azul)
    # ================================================================

    def _h_barras_solo(self, data):
        """Mision BARRAS con sub-fases internas.

        Sub-fases: gimbal -> buscar -> centrar -> esperar -> (avanza paso).

        Centrado con gimbal AL FRENTE, con un offset vertical segun la
        accion de la barra: rojo -> pasar por ARRIBA, verde/azul -> pasar
        por ABAJO. El offset es una fraccion del largo de la barra, para
        que el mismo parametro funcione a cualquier distancia.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_barras = "gimbal"
            self._frames_barras_detectado = 0

        # --- Sub-fase: gimbal al frente ---
        if self._fase_barras == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_frente()
            dron.detener()
            self.mensaje = "Gimbal al frente..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "barras"
                self._frames_barras_detectado = 0
                self._fase_barras = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando barras..."

        # --- Sub-fase: buscar (quieto, esperando deteccion) ---
        elif self._fase_barras == "buscar":
            dron.detener()
            if data and data["detected"]:
                self._frames_barras_detectado += 1
                self.mensaje = (
                    f"Barra {data['color']} ({data['accion']}) vista "
                    f"{self._frames_barras_detectado}/"
                    f"{M.FRAMES_BARRAS_CONFIRMADO}")
                if self._frames_barras_detectado >= M.FRAMES_BARRAS_CONFIRMADO:
                    self._frames_barras_detectado = 0
                    self.frames_centrado = 0
                    self._fase_barras = "centrar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrando barra..."
            else:
                self._frames_barras_detectado = 0
                if self.transcurrido > M.TIMEOUT_BUSQUEDA_BARRAS:
                    self.detector = None
                    self._avanzar_paso("Barra no encontrada; aterrizando")
                else:
                    self.mensaje = (f"Buscando barras "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.TIMEOUT_BUSQUEDA_BARRAS:.0f}s")

        # --- Sub-fase: centrar ---
        elif self._fase_barras == "centrar":
            if not (data and data["detected"]):
                dron.detener()
                self._fase_barras = "buscar"
                self.t_estado = time.time()
                self._frames_barras_detectado = 0
                self.mensaje = "Barra perdida; volviendo a buscar"
            else:
                derecha, arriba, ok = self.centrado_barras(data)
                dron.mover(derecha=derecha, arriba=arriba)
                self.mensaje = (f"Centrando barra {data['accion']}  "
                                f"ajuste={data['ajuste_px']:+.0f}px  "
                                f"err_x={data['error_x']:+d}")
                if self.confirmar_centrado(ok):
                    self._fase_barras = "esperar"
                    self.t_estado = time.time()
                    self.mensaje = "Centrado; manteniendo posicion..."
                elif self.transcurrido > M.TIMEOUT_CENTRADO:
                    self.detector = None
                    self._avanzar_paso("Timeout centrando barra; aterrizando")

        # --- Sub-fase: mantener posicion N segundos ---
        elif self._fase_barras == "esperar":
            if data and data["detected"]:
                derecha, arriba, _ = self.centrado_barras(data)
                dron.mover(derecha=derecha, arriba=arriba)
            else:
                dron.detener()
            self.mensaje = (f"Barra centrada "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CENTRADO_BARRAS:.1f}s")
            if self.transcurrido > M.T_ESPERA_CENTRADO_BARRAS:
                dron.detener()
                self.detector = None
                self._avanzar_paso("Barra centrada; aterrizando")



    # ================================================================
    # HANDLERS — MODO MANUAL   - Tecla 9
    # ================================================================

    def _h_manual(self, data):
        self.sticks_de_fase()
        dron = self.dron
        if self._manual_terminar:
            self._manual_terminar = False
            self._manual_dir = {}
            dron.detener()
            self._avanzar_paso("Fin del control manual")
            return
        if time.time() < self._manual_hasta and self._manual_dir:
            dron.mover(**self._manual_dir)
            activo = ", ".join(f"{k}={v:+.2f}"
                                for k, v in self._manual_dir.items())
            self.mensaje = f"MANUAL  {activo}"
        else:
            dron.detener()
            self._manual_dir = {}
            self.mensaje = ("MANUAL  estacionario | wasd r/f z/c mover | "
                            "t/g gimbal | x aterrizar")

    # ================================================================
    # HANDLERS — SECUENCIA Personalizada - Tecla 0
    # ================================================================

    def _h_secuencia(self, data):
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            params = self.paso_actual.params if self.paso_actual else {}
            self._secuencia_actual = params.get(
                "secuencia", M.SECUENCIA_PERSONALIZADA)
            self._paso_secuencia = 0
            self._sec_paso_inicializado = False
            self.t_estado = time.time()
            self.mensaje = (f"Secuencia con {len(self._secuencia_actual)} pasos")

        if self._paso_secuencia >= len(self._secuencia_actual):
            dron.detener()
            self._avanzar_paso("Secuencia terminada")
            return
        if self.paso_secuencia(dron):
            dron.detener()
            self._paso_secuencia += 1
            self._sec_paso_inicializado = False
            self.t_estado = time.time()
            self.mensaje = (f"Paso {self._paso_secuencia + 1}/"
                            f"{len(self._secuencia_actual)}")

    # helper de _h_secuencia
    def paso_secuencia(self, dron):
        """Ejecuta el paso actual de la secuencia. True si termino."""
        paso = self._secuencia_actual[self._paso_secuencia]
        if isinstance(paso, tuple):
            paso = {"t": paso[0], **paso[1]}

        n = f"{self._paso_secuencia + 1}/{len(M.SECUENCIA_PERSONALIZADA)}"
        ejes = {k: v for k, v in paso.items()
                if k in ("adelante", "derecha", "arriba", "giro")}

        if not self._sec_paso_inicializado:
            self._sec_paso_inicializado = True
            if ejes or "yaw" in paso or "dist" in paso:
                dron.habilitar_sticks()
            if "yaw" in paso:
                dron.iniciar_giro(paso["yaw"])
            elif "dist" in paso:
                dron.iniciar_medicion_distancia()

        terminado = False

        if "yaw" in paso:
            terminado, err = dron.paso_giro()
            self.mensaje = f"Paso {n}: giro, error {err:+.0f} deg"

        elif "dist" in paso:
            recorrido = dron.distancia_recorrida()
            v_obj = paso.get("v", V_OBJETIVO_DEFECTO)
            direccion = {k: (1.0 if v > 0 else -1.0)
                         for k, v in ejes.items()} or {"adelante": 1.0}
            stick = dron.mover_velocidad(direccion, v_obj)
            self.mensaje = (f"Paso {n}: {recorrido:.2f}/{paso['dist']:.2f} m  "
                            f"v={dron.velocidad_horizontal():.2f}/{v_obj:.2f}  "
                            f"stick={stick:.3f}")
            if self.transcurrido > 4.0 and dron.velocidad_horizontal() < 0.03:
                self.aviso(f"paso {n}: hay stick pero la velocidad medida es "
                           f"~0; el dron no se esta moviendo")
            if recorrido >= paso["dist"]:
                terminado = True

        else:
            dur = paso.get("t", 1.0)
            if ejes:
                dron.mover(**ejes)
                desc = ", ".join(f"{k}={v:+.2f}" for k, v in ejes.items())
            else:
                dron.detener()
                desc = "pausa"
            self.mensaje = f"Paso {n}: {desc}  {self.transcurrido:.1f}/{dur:.1f}s"
            terminado = self.transcurrido >= dur

        if not terminado and self.transcurrido > M.T_PASO_MAX:
            print(f"[FSM] Paso {n} supero {M.T_PASO_MAX:.0f}s; continuando.")
            terminado = True

        return terminado


    # ================================================================
    # TRACKER DE CAJAS (mision MULTI_CAJAS)
    # ================================================================

    def _track_cajas(self, data):
        """Tracker por proximidad: asigna IDs estables a las cajas y
        mantiene los tracks vivos T_TRACK_MEMORIA_S segundos aunque no
        se detecten (anti-flicker).

        Devuelve self._tracked_boxes (lista de dicts con id, cx, cy,
        area, ar, ang, score, detected, last_seen).
        """
        ahora = time.time()
        candidatos = (list(data.get("candidatos", []))
                      if data and data.get("detected") else [])

        usados = [False] * len(candidatos)

        # 1) Matching: cada track busca su candidato mas cercano
        for t in self._tracked_boxes:
            mejor_idx = -1
            mejor_dist = M.UMBRAL_TRACKING_PX
            for i, c in enumerate(candidatos):
                if usados[i]:
                    continue
                d = math.hypot(t["cx"] - c["cx"], t["cy"] - c["cy"])
                if d < mejor_dist:
                    mejor_dist = d
                    mejor_idx = i
            if mejor_idx >= 0:
                c = candidatos[mejor_idx]
                usados[mejor_idx] = True
                t["cx"] = int(c["cx"])
                t["cy"] = int(c["cy"])
                t["area"] = float(c["area"])
                t["ar"] = float(c["ar"])
                t["ang"] = float(c["ang"])
                t["score"] = float(c["score"])
                t["last_seen"] = ahora
                t["detected"] = True
            else:
                t["detected"] = False

        # 2) Nuevos tracks para candidatos no asignados
        for i, c in enumerate(candidatos):
            if usados[i]:
                continue
            self._tracked_boxes.append({
                "id": self._next_track_id,
                "cx": int(c["cx"]),
                "cy": int(c["cy"]),
                "area": float(c["area"]),
                "ar": float(c["ar"]),
                "ang": float(c["ang"]),
                "score": float(c["score"]),
                "last_seen": ahora,
                "detected": True,
            })
            self._next_track_id += 1

        # 3) Purgar tracks viejos (llevan mucho sin verse)
        self._tracked_boxes = [
            t for t in self._tracked_boxes
            if ahora - t["last_seen"] < M.T_TRACK_MEMORIA_S
        ]

        return self._tracked_boxes

    # ================================================================
    # HELPER — eleccion de candidato para el barrido
    # ================================================================

    def _objetivo_barrido(self, data, centro_x, centro_y):
        """Devuelve un dict compatible con self.centrado() eligiendo el
        candidato de MAYOR AREA del frame actual (el mas cercano), en
        lugar del que devuelve el detector por defecto (mejor score).

        Si no hay deteccion, devuelve None. Si el detector no trae lista
        de candidatos, hace fallback al `data` tal cual.
        """
        if not (data and data.get("detected")):
            return None
        cands = data.get("candidatos") or []
        if not cands:
            return data  # fallback: el detector devolvio uno solo
        mejor = max(cands, key=lambda c: float(c.get("area", 0.0)))
        return {
            "detected": True,
            "cx": int(mejor["cx"]),
            "cy": int(mejor["cy"]),
            "error_x": int(mejor["cx"]) - centro_x,
            "error_y": int(mejor["cy"]) - centro_y,
            "area": float(mejor.get("area", 0.0)),
        }


    # ================================================================
    # HANDLERS — MISIoN MULTI_CAJAS - Tecla n
    # ================================================================

    def _h_multi_cajas_solo(self, data):
        """Mision MULTI_CAJAS: visita las cajas una por una.

        Flujo:
            subir -> gimbal_inicial -> buscar -> seleccionar
            -> centrar_gimbal <-> bajar_gimbal (hasta gimbal=-90)
            -> descender -> esperar -> subir_vuelta
            -> (si visitadas < N) gimbal_reencuentro -> buscar
            -> (si visitadas == N) ATERRIZAJE

        Logica de centrado (sin retrocesos):
            - Caja ARRIBA de cy (ey < -UMBRAL_Y): avanzar (acercarse).
            - Caja descentrada lateralmente: corregir solo lateral.
            - Caja centrada lateralmente y gimbal no en -90: bajar
              gimbal un paso de -9 grados.
            - Caja centrada lateralmente y gimbal en -90: descender.
            - Caja ABAJO de cy: NO retroceder; cae en el caso de bajar
              gimbal hasta que la caja cruce cy.

        Tolerancias permisivas (DEADBAND_MULTI_PX, UMBRAL_Y_MULTI_PX):
        solo necesitamos "apuntar bien" antes de bajar gimbal o
        descender, no centrado fino.

        Al entrar en gimbal_reencuentro se resetea el tracker: tras un
        yaw grande, la continuidad de IDs no es fiable y arrancar limpio
        evita confundir una caja con otra.
        """
        self.sticks_de_fase()
        dron = self.dron
        centro_x = data.get("center_x", 0) if data else 0
        centro_y = data.get("center_y", 0) if data else 0

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_multi = "subir"
            self._cajas_visitadas = 0
            self._caja_actual_id = None
            self._gimbal_actual = M.GIMBAL_MULTI_INICIAL
            self._frames_multi_detectado = 0
            self._tracked_boxes = []
            self._next_track_id = 0
            self._visited_ids = set()
            self._descenso_acum = 0.0
            self._t_prev_descenso = time.time()

        # Actualizar tracker y quedarnos con lo visible AHORA
        detectadas = [t for t in self._track_cajas(data) if t["detected"]]

        # --- Sub-fase: subir a altura de mision ---
        if self._fase_multi == "subir":
            h = dron.altura_estimada()
            if h >= M.ALTURA_MULTI_CAJAS_M or self.transcurrido > M.T_SUBIDA_MAX_MULTI:
                dron.detener()
                self._fase_multi = "gimbal_inicial"
                self.t_estado = time.time()
                self.mensaje = "Subida completa; gimbal a -45..."
            else:
                dron.mover(arriba=M.V_SUBIDA_MULTI)
                self.mensaje = (
                    f"Subiendo {h:.2f}/{M.ALTURA_MULTI_CAJAS_M:.2f}m  "
                    f"{self.transcurrido:.1f}/{M.T_SUBIDA_MAX_MULTI:.0f}s")

        # --- Sub-fase: gimbal a -45 ---
        elif self._fase_multi == "gimbal_inicial":
            if self.transcurrido < 0.1:
                dron.gimbal_pitch(M.GIMBAL_MULTI_INICIAL)
                self._gimbal_actual = M.GIMBAL_MULTI_INICIAL
            dron.detener()
            self.mensaje = f"Gimbal a {M.GIMBAL_MULTI_INICIAL:.0f}..."
            if self.transcurrido > M.T_GIMBAL:
                self.detector = "caja"
                self._frames_multi_detectado = 0
                self._fase_multi = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando cajas..."

        # --- Sub-fase: buscar (yaw lento) ---
        elif self._fase_multi == "buscar":
            no_visitadas = [t for t in detectadas
                            if t["id"] not in self._visited_ids]
            if no_visitadas:
                dron.detener()
                self._frames_multi_detectado += 1
                self.mensaje = (
                    f"Viendo {len(no_visitadas)} caja(s) "
                    f"{self._frames_multi_detectado}/"
                    f"{M.FRAMES_MULTI_CAJA_CONFIRMADO}  "
                    f"{self.transcurrido:.1f}/{M.T_BUSQUEDA_MULTI_CAJAS:.0f}s")
                if self._frames_multi_detectado >= M.FRAMES_MULTI_CAJA_CONFIRMADO:
                    self._frames_multi_detectado = 0
                    self._fase_multi = "seleccionar"
                    self.t_estado = time.time()
                    self.mensaje = "Seleccionando caja objetivo..."
            else:
                self._frames_multi_detectado = 0
                if self.transcurrido > M.T_BUSQUEDA_MULTI_CAJAS:
                    dron.detener()
                    self.detector = None
                    if self._cajas_visitadas == 0:
                        self.cambiar(Estado.ATERRIZAJE,
                                     "No se encontraron cajas")
                    else:
                        self.cambiar(
                            Estado.ATERRIZAJE,
                            f"Busqueda agotada "
                            f"({self._cajas_visitadas} visitadas)")
                else:
                    dron.mover(giro=M.V_YAW_BUSQUEDA_MULTI)
                    self.mensaje = (f"Buscando cajas "
                                    f"{self.transcurrido:.1f}/"
                                    f"{M.T_BUSQUEDA_MULTI_CAJAS:.0f}s")

        # --- Sub-fase: seleccionar la mas cercana (mayor area) ---
        elif self._fase_multi == "seleccionar":
            dron.detener()
            no_visitadas = [t for t in detectadas
                            if t["id"] not in self._visited_ids]
            if not no_visitadas:
                self._fase_multi = "buscar"
                self.t_estado = time.time()
                self._frames_multi_detectado = 0
                self.mensaje = "Cajas perdidas; volviendo a buscar"
            else:
                objetivo = max(no_visitadas, key=lambda t: t["area"])
                self._caja_actual_id = objetivo["id"]
                self._fase_multi = "centrar_gimbal"
                self.t_estado = time.time()
                self.frames_centrado = 0
                self.mensaje = (f"Objetivo ID={objetivo['id']} "
                                f"area={objetivo['area']:.0f}  "
                                f"gimbal={self._gimbal_actual:.0f}")

        # --- Sub-fase: centrar / acercar / bajar gimbal ---
        elif self._fase_multi == "centrar_gimbal":
            obj = next((t for t in detectadas
                        if t["id"] == self._caja_actual_id), None)
            if obj is None:
                dron.detener()
                self._fase_multi = "recuperar"
                self.t_estado = time.time()
                self.mensaje = "Objetivo perdido; recuperando..."
            else:
                ex = int(obj["cx"]) - centro_x
                ey = int(obj["cy"]) - centro_y
                lateral = max(-M.SALIDA_MAX_CENTRADO_MULTI,
                              min(M.SALIDA_MAX_CENTRADO_MULTI,
                                  M.KP_CENTRADO_MULTI * ex))
                lateral_ok = abs(ex) < M.DEADBAND_MULTI_PX
                caja_arriba = ey < -M.UMBRAL_Y_MULTI_PX
                en_final = self._gimbal_actual <= M.GIMBAL_MULTI_FINAL + 0.5

                # 1) Caja lejos (arriba de cy): acercarse avanzando.
                if caja_arriba:
                    dron.mover(adelante=M.V_AVANCE_MULTI, derecha=lateral)
                    self.mensaje = (
                        f"Avanzando ID={obj['id']} "
                        f"err=({ex:+d},{ey:+d}) "
                        f"gimbal={self._gimbal_actual:.0f}")

                # 2) Descentrado lateral: corregir solo lateral.
                elif not lateral_ok:
                    dron.mover(derecha=lateral)
                    self.mensaje = (
                        f"Centrando lateral ID={obj['id']} "
                        f"err_x={ex:+d} "
                        f"gimbal={self._gimbal_actual:.0f}")

                # 3) Centrado lateral y gimbal en -90: descender.
                elif en_final:
                    dron.detener()
                    self._fase_multi = "descender"
                    self.t_estado = time.time()
                    self._descenso_acum = 0.0
                    self._t_prev_descenso = time.time()
                    self.mensaje = "Centrado y gimbal a -90; descendiendo"

                # 4) Centrado lateral, gimbal no en -90: bajar gimbal.
                #    Cubre el caso "caja abajo de cy": en vez de retroceder,
                #    el gimbal se inclina hasta que la caja cruce cy.
                else:
                    dron.detener()
                    self._fase_multi = "bajar_gimbal"
                    self.t_estado = time.time()
                    self.mensaje = (
                        f"Centrado; bajando gimbal "
                        f"desde {self._gimbal_actual:.0f}")

        # --- Sub-fase: bajar gimbal un paso de -9 ---
        elif self._fase_multi == "bajar_gimbal":
            if self.transcurrido < 0.1:
                self._gimbal_actual += M.GIMBAL_MULTI_PASO
                if self._gimbal_actual < M.GIMBAL_MULTI_FINAL:
                    self._gimbal_actual = M.GIMBAL_MULTI_FINAL
                dron.gimbal_pitch(float(self._gimbal_actual))
            dron.detener()
            self.mensaje = (f"Bajando gimbal a "
                            f"{self._gimbal_actual:.0f}...")
            if self.transcurrido > M.T_GIMBAL:
                self._fase_multi = "centrar_gimbal"
                self.t_estado = time.time()
                self.mensaje = "Re-centrando..."

        # --- Sub-fase: descender manteniendo centrado lateral ---
        elif self._fase_multi == "descender":
            obj = next((t for t in detectadas
                        if t["id"] == self._caja_actual_id), None)
            ahora = time.time()
            dt = min(ahora - self._t_prev_descenso, 0.2)
            self._t_prev_descenso = ahora

            if obj is not None:
                ex = int(obj["cx"]) - centro_x
                lateral = max(-M.SALIDA_MAX_CENTRADO_MULTI,
                              min(M.SALIDA_MAX_CENTRADO_MULTI,
                                  M.KP_CENTRADO_MULTI * ex))
                dron.mover(derecha=lateral, arriba=-M.V_DESCENSO_CAJAS)
                self._descenso_acum += dt
                self.mensaje = (f"Descendiendo {self._descenso_acum:.1f}/"
                                f"{M.T_DESCENSO_CAJAS:.1f}s  "
                                f"h~{dron.altura_estimada():.2f}m")
            else:
                dron.detener()
                self.mensaje = "Caja perdida - descenso en pausa"

            if self._descenso_acum >= M.T_DESCENSO_CAJAS:
                dron.detener()
                self._fase_multi = "esperar"
                self.t_estado = time.time()
                self.mensaje = "Altura de inspeccion; manteniendo"
            elif self.transcurrido > M.TIMEOUT_DESCENSO_CAJAS:
                dron.detener()
                self._fase_multi = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Timeout descendiendo; subiendo"

        # --- Sub-fase: hover sobre la caja (solo lateral) ---
        elif self._fase_multi == "esperar":
            obj = next((t for t in detectadas
                        if t["id"] == self._caja_actual_id), None)
            if obj is not None:
                ex = int(obj["cx"]) - centro_x
                lateral = max(-M.SALIDA_MAX_CENTRADO_MULTI,
                              min(M.SALIDA_MAX_CENTRADO_MULTI,
                                  M.KP_CENTRADO_MULTI * ex))
                dron.mover(derecha=lateral)
            else:
                dron.detener()
            self.mensaje = (f"Sobre la caja {self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_CAJAS:.1f}s")
            if self.transcurrido > M.T_ESPERA_CAJAS:
                dron.detener()
                self._fase_multi = "subir_vuelta"
                self.t_estado = time.time()
                self.mensaje = "Caja visitada; subiendo"

        # --- Sub-fase: subir tras visitar ---
        elif self._fase_multi == "subir_vuelta":
            h = dron.altura_estimada()
            if h >= M.ALTURA_MULTI_CAJAS_M or self.transcurrido > M.T_SUBIDA_MAX_MULTI:
                dron.detener()
                if self._caja_actual_id is not None:
                    self._visited_ids.add(self._caja_actual_id)
                self._cajas_visitadas += 1
                self._caja_actual_id = None

                if self._cajas_visitadas >= M.N_CAJAS_OBJETIVO:
                    self.detector = None
                    self.cambiar(
                        Estado.ATERRIZAJE,
                        f"Todas las cajas visitadas ({self._cajas_visitadas})")
                else:
                    self._fase_multi = "gimbal_reencuentro"
                    self.t_estado = time.time()
                    self.mensaje = (f"Caja {self._cajas_visitadas}/"
                                    f"{M.N_CAJAS_OBJETIVO} visitada")
            else:
                dron.mover(arriba=M.V_SUBIDA_MULTI)
                self.mensaje = (
                    f"Subiendo {h:.2f}/{M.ALTURA_MULTI_CAJAS_M:.2f}m  "
                    f"{self.transcurrido:.1f}/{M.T_SUBIDA_MAX_MULTI:.0f}s")

        # --- Sub-fase: gimbal de reencuentro (-60) + reset tracker ---
        elif self._fase_multi == "gimbal_reencuentro":
            if self.transcurrido < 0.1:
                dron.gimbal_pitch(M.GIMBAL_MULTI_REENCUENTRO)
                self._gimbal_actual = M.GIMBAL_MULTI_REENCUENTRO
                # Reset del tracker: tras un yaw grande, la continuidad de
                # IDs por proximidad no es fiable. Arrancamos limpio.
                self._tracked_boxes = []
                self._next_track_id = 0
            dron.detener()
            self.mensaje = f"Gimbal a {M.GIMBAL_MULTI_REENCUENTRO:.0f}..."
            if self.transcurrido > M.T_GIMBAL:
                self._frames_multi_detectado = 0
                self._fase_multi = "buscar"
                self.t_estado = time.time()
                self.mensaje = "Buscando cajas restantes..."

        # --- Sub-fase: recuperar objetivo perdido ---
        elif self._fase_multi == "recuperar":
            dron.detener()
            obj = next((t for t in self._tracked_boxes
                        if t["id"] == self._caja_actual_id), None)
            if obj is not None and obj["detected"]:
                self._fase_multi = "centrar_gimbal"
                self.t_estado = time.time()
                self.frames_centrado = 0
                self.mensaje = "Objetivo recuperado; centrando"
            elif self.transcurrido > M.T_RECUPERAR_MULTI_CAJAS:
                if self._caja_actual_id is not None:
                    self._visited_ids.add(self._caja_actual_id)
                self._cajas_visitadas += 1
                self._caja_actual_id = None
                if self._cajas_visitadas >= M.N_CAJAS_OBJETIVO:
                    self.detector = None
                    self.cambiar(
                        Estado.ATERRIZAJE,
                        "Cajas agotadas (con recuperacion fallida)")
                else:
                    self._fase_multi = "subir_vuelta"
                    self.t_estado = time.time()
                    self.mensaje = "Objetivo no recuperado; subiendo"
            else:
                self.mensaje = (f"Recuperando objetivo ID="
                                f"{self._caja_actual_id}  "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_RECUPERAR_MULTI_CAJAS:.1f}s")


#=========================================================================
#=========================================================================


    def _saltar_a(self, estado, motivo=""):
        """Salta a un estado concreto dentro de la lista de pasos actual."""
        for i, paso in enumerate(self._pasos):
            if paso.estado == estado:
                self._paso_idx = i
                self._entrar_paso_actual(motivo)
                return
        self.cambiar(Estado.ATERRIZAJE, motivo or "Saltando a aterrizaje")

    def _h_test_altura_aruco(self, data):
        """Prueba de correccion de altura con ArUco.

        Sub-fases: gimbal -> validar -> esperar -> (avanzar paso).
        Al terminar, _avanzar_paso() manda a ATERRIZAJE (es el unico paso
        de MISION_TEST_ALTURA, asi que el motor cierra la mision).

        La validacion exige N muestras consecutivas con dispersion < TOL.
        Si se pierde el ArUco o la dispersion es alta, el buffer se vacia
        y se reintenta; si pasa T_VALIDAR_ALTURA_ARUCO, se abandona y se
        mantiene la altura estimada.
        """
        self.sticks_de_fase()
        dron = self.dron

        if not self._paso_iniciado:
            self._paso_iniciado = True
            self._fase_altura = "gimbal"
            self._buffer_z.clear()
            self._h_antes = dron.altura_estimada()

        # --- Sub-fase: gimbal abajo ---
        if self._fase_altura == "gimbal":
            if self.transcurrido < 0.1:
                dron.gimbal_abajo()
            dron.detener()
            self.mensaje = "Gimbal abajo para medir ArUco..."
            if self.transcurrido > M.T_GIMBAL:
                aruco_id = self.paso_actual.params.get("aruco_id", M.ARUCO_ID)
                self.aruco.set_target_id(aruco_id,
                             M.ARUCO_TAMANOS_M[aruco_id])
                self.detector = "aruco"
                self.aruco.reiniciar_tracking()
                self.t_estado = time.time()
                self._buffer_z.clear()
                self._fase_altura = "validar"
                self.mensaje = "Validando lectura de altura..."

        # --- Sub-fase: validar (hover, acumular muestras) ---
        elif self._fase_altura == "validar":
            dron.detener()   # quieto mientras valida

            if data and data["detected"]:
                self._buffer_z.append(data["z"])
                n = len(self._buffer_z)
                self.mensaje = (f"Validando altura {n}/"
                                f"{M.ALTURA_ARUCO_MUESTRAS}  "
                                f"z={data['z']:.2f}m  "
                                f"h_est={dron.altura_estimada():.2f}m")

                if n >= M.ALTURA_ARUCO_MUESTRAS:
                    disp = max(self._buffer_z) - min(self._buffer_z)
                    if disp < M.ALTURA_ARUCO_TOL_M:
                        z_med = sum(self._buffer_z) / n
                        dron.corregir_altura(z_med)
                        self.mensaje = (f"Altura corregida: "
                                        f"{self._h_antes:.2f} -> "
                                        f"{z_med:.2f} m  (disp={disp:.3f})")
                        self.detector = None
                        dron.gimbal_frente()
                        self._fase_altura = "esperar"
                        self.t_estado = time.time()
                    else:
                        # Ruidosa: descarta y vuelve a empezar el buffer.
                        self._buffer_z.clear()
            else:
                self._buffer_z.clear()
                self.mensaje = ("Sin ArUco; esperando deteccion "
                                f"{self.transcurrido:.1f}/"
                                f"{M.T_VALIDAR_ALTURA_ARUCO:.0f}s")

            if self._fase_altura == "validar" and \
            self.transcurrido > M.T_VALIDAR_ALTURA_ARUCO:
                self.aviso("no se pudo validar altura por ArUco; "
                        "se mantiene la estimada")
                self.detector = None
                dron.gimbal_frente()
                self._fase_altura = "esperar"
                self.t_estado = time.time()

        # --- Sub-fase: hover 15s ---
        elif self._fase_altura == "esperar":
            dron.detener()
            self.mensaje = (f"Hover post-correccion  "
                            f"h={dron.altura_estimada():.2f}m  "
                            f"{self.transcurrido:.1f}/"
                            f"{M.T_ESPERA_ALTURA:.1f}s")
            if self.transcurrido > M.T_ESPERA_ALTURA:
                self._avanzar_paso("Test de altura terminado")



# ==================== MAIN ====================


def main():
    print("IMAV 2026 - Maquina de estados\n")

    dji = V.conectar()

    url_video = V.elegir_fuente(dji)
    print(f"Abriendo video: {url_video}")
    lector = V.LectorVideo(url_video)
    if not lector.abierto():
        print("Error: no se pudo abrir el stream.")
        print("  MediaMTX: docker compose -f compose.video-test.yaml up -d")
        print("            y abre el dashboard para que el dron publique.")
        dji.stopTelemetryStream()
        sys.exit(1)
    lector.start()

    dron = Dron(dji)
    fsm = MaquinaEstados(dron)
    hud = V.HUD()

    cv2.namedWindow(V.VENTANA, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(V.VENTANA, 960, 540)
    print("\nVentana abierta. Enfocala (clic) y usa las teclas.\n")

    ultimo_seq = -1
    t_ultimo_frame = time.time()
    detenido_por_video = False

    try:
        while not fsm.salir:
            frame, seq = lector.leer()

            if frame is not None and seq != ultimo_seq:
                ultimo_seq = seq
                t_ultimo_frame = time.time()
                detenido_por_video = False

                frame_completo = frame
                if V.ANCHO_PROCESO and frame.shape[1] > V.ANCHO_PROCESO:
                    escala = V.ANCHO_PROCESO / frame.shape[1]
                    frame = cv2.resize(frame, None, fx=escala, fy=escala,
                                       interpolation=cv2.INTER_AREA)

                anotado = fsm.tick(frame, frame_completo)
                cv2.imshow(V.VENTANA, hud.dibujar(anotado, fsm))
            else:
                sin_video = time.time() - t_ultimo_frame

                if sin_video > V.FRAME_VIEJO_DETENER and dron.puede_estar_volando:
                    if not detenido_por_video:
                        print(f"[VIDEO] {sin_video:.1f}s sin imagen nueva; "
                              f"deteniendo el dron.")
                        detenido_por_video = True
                    dron.detener()

                if sin_video > V.SIN_VIDEO_ABORTA and dron.puede_estar_volando:
                    fsm.abortar("perdida de video en vuelo")

                if lector.reconexiones > V.RECONEXIONES_MAX:
                    print("[VIDEO] Demasiados intentos de reconexion.")
                    break

                time.sleep(0.005)

            if cv2.getWindowProperty(V.VENTANA, cv2.WND_PROP_VISIBLE) < 1:
                break

            key = cv2.waitKey(1) & 0xFF
            if key != 255:
                if key == ord('h'):
                    visible = hud.toggle()
                    print(f"[HUD] {'visible' if visible else 'oculto'}")
                else:
                    fsm.procesar_tecla(key)

            if fsm.estado == Estado.FIN:
                fsm.cambiar(Estado.IDLE, "Listo para otra mision")

    except KeyboardInterrupt:
        print("\nCtrl+C")
        if dron.puede_estar_volando:
            print("El dron podria estar en el aire: aterrizando.")
            dron.aterrizaje_emergencia()
            time.sleep(5)

    finally:
        dron.cerrar()
        lector.detener()
        time.sleep(0.3)
        cv2.destroyAllWindows()
        dji.stopTelemetryStream()
        print(f"Cerrado. Frames perdidos: {lector.frames_perdidos}, "
              f"reconexiones: {lector.reconexiones}")


if __name__ == "__main__":
    main()
#!/usr/bin/env python3
"""
interfaz_3_expo.py - Todo lo que conecta la FSM con el mundo exterior.

Tres cosas con la misma naturaleza (I/O, no logica de mision) y que rara vez
se tocan al afinar una mision:

    1. Conexion con WildBridge (telemetria + control DJI).
    2. Captura de video (pipeline GStreamer/FFmpeg + hilo lector).
    3. HUD sobre el frame (dibujo de estado).

La FSM (mision_imav_3.py) importa de aqui `conectar`, `elegir_fuente`,
`LectorVideo`, `HUD` y las constantes de video. Aqui NO hay misiones ni
percepcion. Si vas a afinar una mision (velocidades, tiempos, orden de
fases) esto NO es el archivo: eso vive en misiones_3.py.
"""

import os

# Debe ir ANTES de importar cv2.
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|reorder_queue_size;0"
)
os.environ["OPENCV_LOG_LEVEL"] = "ERROR"

import cv2
import sys
import time
import threading

from misiones_3_expo import (
    Estado, ESTADOS_TEST,
    TECLAS_MISION, TECLAS_TEST,        # <-- AÑADIR
)


# ==================== CONFIGURACION DE VIDEO ====================

DRONE_NAME = "drone_1"
URL_MEDIAMTX = f"rtsp://127.0.0.1:8554/{DRONE_NAME}"
ANCHO_PROCESO = 960
USAR_GSTREAMER = True
FRAME_VIEJO_DETENER = 0.5
SIN_VIDEO_ABORTA = 4.0
RECONEXIONES_MAX = 5
VENTANA = "IMAV 2026 - WildBridge"


# ==================== CONEXION WILDBRIDGE ====================

def conectar():
    print("Conectando a WildBridge...")

    drone_ip = None
    if "--ip" in sys.argv:
        i = sys.argv.index("--ip")
        if i + 1 < len(sys.argv):
            drone_ip = sys.argv[i + 1]

    if not drone_ip:
        drone_ip = discover_drone(timeout=3.0)
    if not drone_ip:
        drone_ip = input("No se auto-detecto la IP. Ingresa la IP del "
                         "celular: ").strip()
    if not drone_ip:
        print("Error: se requiere una IP para continuar.")
        sys.exit(1)

    dji = DJIInterface(IP_RC=drone_ip)
    print(f"Conectado a WildBridge en: {drone_ip}")
    dji.startTelemetryStream()
    time.sleep(1)
    return dji


def elegir_fuente(dji):
    if "--video" in sys.argv:
        i = sys.argv.index("--video")
        if i + 1 < len(sys.argv):
            elegido = sys.argv[i + 1]
            if elegido == "rc":
                return dji.getVideoSource()
            if elegido != "mediamtx":
                return elegido
    return URL_MEDIAMTX


# ==================== CAPTURA DE VIDEO ====================

def hay_gstreamer():
    for linea in cv2.getBuildInformation().splitlines():
        if "GStreamer" in linea:
            return "YES" in linea.upper()
    return False


def pipeline_gstreamer(url):
    return (
        f"rtspsrc location={url} latency=0 protocols=tcp ! "
        "rtph264depay ! h264parse ! avdec_h264 ! "
        "videoconvert ! appsink drop=true max-buffers=1 sync=false"
    )


def abrir_captura(url):
    if USAR_GSTREAMER and hay_gstreamer() and url.startswith("rtsp://"):
        cap = cv2.VideoCapture(pipeline_gstreamer(url), cv2.CAP_GSTREAMER)
        if cap.isOpened():
            print("[VIDEO] Backend: GStreamer (drop=true)")
            return cap
        print("[VIDEO] GStreamer no abrio; usando FFmpeg.")

    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print("[VIDEO] Backend: FFmpeg")
    return cap


class LectorVideo(threading.Thread):

    def __init__(self, url):
        super().__init__(daemon=True, name="LectorVideo")
        self.url = url
        self.cap = abrir_captura(url)
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._corriendo = True
        self.reconexiones = 0
        self.frames_perdidos = 0

    def abierto(self):
        return self.cap is not None and self.cap.isOpened()

    def leer(self):
        with self._lock:
            if self._frame is None:
                return None, self._seq
            return self._frame, self._seq

    def detener(self):
        self._corriendo = False

    def run(self):
        while self._corriendo:
            if not self.abierto():
                self.reconexiones += 1
                print(f"[VIDEO] Reconectando ({self.reconexiones})...")
                if self.cap:
                    self.cap.release()
                time.sleep(1.0)
                self.cap = abrir_captura(self.url)
                continue

            ret, frame = self.cap.read()
            if not ret:
                self.frames_perdidos += 1
                if self.frames_perdidos % 200 == 0:
                    print(f"[VIDEO] {self.frames_perdidos} frames perdidos; "
                          f"reabriendo la captura.")
                    self.cap.release()
                    self.cap = None
                time.sleep(0.005)
                continue

            with self._lock:
                self._frame = frame
                self._seq += 1

        if self.cap:
            self.cap.release()

# ==================== Funciones aux teclas ====================
def _tecla_a_str(k):
    """k suele ser ord('algo'). Lo devolvemos como el caracter legible."""
    if isinstance(k, int) and 32 <= k < 127:
        return chr(k)
    return f"[{k}]"


def _etiquetas(diccionario, etiqueta_de_valor):
    """{tecla: valor} -> ['3:algo', '4:otro', ...]"""
    return [f"{_tecla_a_str(k)}:{etiqueta_de_valor(v)}"
            for k, v in diccionario.items()]


def _envolver(items, ancho=70):
    """Une items con '  ' y reparte en lineas de <=ancho caracteres."""
    lineas, linea = [], ""
    for it in items:
        if linea and len(linea) + 2 + len(it) > ancho:
            lineas.append(linea)
            linea = it
        else:
            linea = (linea + "  " + it) if linea else it
    if linea:
        lineas.append(linea)
    return lineas

# ==================== HUD ====================

class HUD:
    """Dibuja el estado de la FSM sobre el frame. Guarda sus propios FPS."""

    def __init__(self):
        self._fps = 0.0
        self._fps_frames = 0
        self._fps_t0 = time.time()
        self.visible = True

        # --- Ayuda autogenerada desde los dicts de misiones_3 ---
        # Si anades una tecla en TECLAS_MISION o TECLAS_TEST,
        # aparece aqui sola, sin tocar este archivo.
        self._ayuda_tierra = self._construir_ayuda_tierra()
        self._ayuda_vuelo  = self._construir_ayuda_vuelo()
        self._ayuda_test   = self._construir_ayuda_test()

    def _construir_ayuda_tierra(self):
        # 1 y 2 son casos especiales (no estan en ningun dict), van a mano
        items = ["", ""]
        # TECLAS_TEST: (detector, estado, etiqueta, gimbal)
        items += _etiquetas(TECLAS_TEST, lambda v: v[2])
        return _envolver(items)

    def _construir_ayuda_vuelo(self):
        # TECLAS_MISION: {tecla: nombre_mision}
        items = _etiquetas(TECLAS_MISION, lambda v: v)
        return _envolver(items)

    def _construir_ayuda_test(self):
        items = _etiquetas(TECLAS_TEST, lambda v: v[2])
        items += ["x:salir", "wasd/rf/z:mover", "t/g:gimbal"]
        return _envolver(items)

    def toggle(self):
        """Alterna la visibilidad del texto. Devuelve el nuevo estado."""
        self.visible = not self.visible
        return self.visible

    def set_visible(self, v):
        self.visible = bool(v)

    def _draw_text(self, frame, texto, x, y, escala, color, grosor=1, grosor_fondo=3):
        """Método auxiliar para dibujar texto con contorno (mejor visibilidad)."""
        font = cv2.FONT_HERSHEY_SIMPLEX
        # Sombra/Contorno negro
        cv2.putText(frame, texto, (x, y), font, escala, (0, 0, 0), grosor_fondo, cv2.LINE_AA)
        # Texto de color
        cv2.putText(frame, texto, (x, y), font, escala, color, grosor, cv2.LINE_AA)

    def dibujar(self, frame, fsm):
        if not self.visible:
            return frame
        
        dron = fsm.dron
        s = dron.estado()

        self._fps_frames += 1
        t = time.time() - self._fps_t0
        if t >= 1.0:
            self._fps = self._fps_frames / t
            self._fps_frames = 0
            self._fps_t0 = time.time()

        # --- Preparación de Textos ---
        vuelo = "EN VUELO" if dron.en_vuelo else ("VUELO NO CONFIRMADO" if dron.despegue_comandado else "")
        
        # OVERRIDE: Solo se muestra si el dron está en el aire o la PC tiene el control activo
        estados_control_activo = {
            Estado.DESPEGUE, Estado.ARUCO_SOLO, Estado.CAJAS_SOLO, 
            Estado.VENTANA_SOLO, Estado.BARRAS_SOLO, Estado.SECUENCIA
        }
        mostrar_override = s['override'] and (dron.en_vuelo or fsm.estado in estados_control_activo)
        
        override_txt = "!!OVERRIDE!!" if mostrar_override else ""
        color_override = (255, 0, 255) if mostrar_override else (0, 255, 0) # Rosa/Magenta si hay override

        # Título claro
        nombre_mision = fsm.mision_nombre if fsm.mision_nombre != "ninguna" else "IDLE"
        l1 = f"Mision: {nombre_mision}  |  Fase: {fsm.estado.name}"

        # Odometría + yaw de odom (una sola lectura cada uno)
        x, y, z = dron.posicion_odom()
        yaw_o = dron.yaw_odom_fsm()
        
        # Batería: Cambia a Rojo si es menor al 20%
        color_bat = (0, 0, 255) if s['bateria'] < 20 else (0, 255, 0)

        # l2 ahora lleva TODO en una línea: bat, head, h~, pos (x,y,z), yaw_odom
        l2 = (f"Bat {s['bateria']}%  head {s['heading']:+.0f}  "
            f"h~{dron.altura_estimada():.2f}m  "
            f"pos ({x:+.2f},{y:+.2f},{z:+.2f})  "
            f"yaw {yaw_o:+.0f}")
        
        
        
        l3 = f"v={dron.velocidad_horizontal():.2f}m/s  {self._fps:.1f}fps  {vuelo}  {override_txt}"
        l4 = f"Msg: {fsm.mensaje}"

        # --- Ayuda Contextual ---
        mostrar_ayuda = fsm.estado in (Estado.IDLE, Estado.MANUAL) or fsm.estado in ESTADOS_TEST

        if fsm.estado == Estado.MANUAL:
            lineas_ayuda = [
                "w/s adelante  a/d lateral  r/f altura  z/c giro",
                "t/g gimbal  x aterrizar",
                "tests: 1 2 7 8 v b i ",
            ]

        elif fsm.estado in ESTADOS_TEST:
            lineas_ayuda = self._ayuda_test

        elif fsm.estado == Estado.IDLE:
            lineas_ayuda = []
            for i, l in enumerate(self._ayuda_tierra):
                lineas_ayuda.append(("TIERRA   " if i == 0 else "         ") + l)
            for i, l in enumerate(self._ayuda_vuelo):
                lineas_ayuda.append(("VUELO    " if i == 0 else "         ") + l)

        else:
            lineas_ayuda = []

        # --- Controles Globales ---
        if fsm.estado in (Estado.CONTROL_PILOTO, Estado.MANUAL):
            controles = "ESPACIO:ATERRIZAR YA  h:HUD  q:salir"
        else:
            controles = "esc:MANUAL  ESPACIO:ATERRIZAR YA  h:HUD  q:salir"

        # --- Dibujo en Pantalla ---

        # Fila 1: mision+fase a la izquierda, controles a la derecha
        y = 24
        self._draw_text(frame, l1, 10, y, 0.6, (0, 255, 255))

        # Ancho real de l1 para saber donde empieza el texto de controles
        (fw1, _), _ = cv2.getTextSize(l1, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
        x_controles = 10 + fw1 + 30   # 30 px de separacion
        self._draw_text(frame, controles, x_controles, y, 0.55, (255, 200, 0))

        # Fila 2 en adelante # Fila 2: bat | head | h~ | pos | yaw (una sola línea)
        y += 24
        self._draw_text(frame, l2, 10, y, 0.55, color_bat)
        y += 20
        self._draw_text(frame, l3, 10, y, 0.55, color_override)
        y += 30
        self._draw_text(frame, l4, 10, y, 0.55, (0, 255, 255))# Amarillo
        
        # Bloque Inferior (Ayuda y Controles)
        # Calculamos la altura dinámicamente para evitar que se amontonen
        if mostrar_ayuda and lineas_ayuda:
            escala_ayuda = 0.6
            paso_y = 24
            y_ayuda = frame.shape[0] - 15 - (len(lineas_ayuda) * paso_y)
            for linea in lineas_ayuda:
                self._draw_text(frame, linea, 10, y_ayuda, escala_ayuda, (0, 255, 0))
                y_ayuda += paso_y
            

        return frame
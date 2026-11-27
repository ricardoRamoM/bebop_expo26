#!/usr/bin/env python3
"""
aruco.py - Detector ArUco 5x5 ID=0 con tracking, para el dron.

Configuracion final (validada sobre dron1.mp4 y DRONLUZ.mp4):
  - Detector variante 3 (WinSizeMin=7, Const=3): mejor en foco y natural.
  - Preprocesado DESACTIVADO: gris crudo es mejor en ambos casos.
  - Filtro de cuadrados desactivado.
  - Tracking por ROI activo.

ADAPTACION AL DRON (unico anadido; la logica de deteccion no cambia):
  La clase DetectorAruco envuelve el pipeline dual y guarda el estado de
  tracking que en el script standalone vivia en el bucle de main
  (ultimo_centro, ultimo_lado, frames_perdidos). Expone
      procesar(frame) -> (imagen_anotada, datos)
  con el contrato comun del modulo de percepcion, para que la maquina de
  estados use el mismo controlador de centrado que con los demas
  detectores.

  El frame que llegue se lleva a ANCHO_TRABAJO x ALTO_TRABAJO antes de
  detectar, igual que hacia main(), y las coordenadas se devuelven en la
  escala del frame recibido.

  Lo que entrega: CENTRO (cx/cy y error en pixeles), DISTANCIA (z y
  distancia en metros) y ORIENTACION (angulo, giro_sugerido, yaw). El
  contrato completo esta documentado junto a reiniciar_tracking().
"""

import cv2
import time
import numpy as np


cv2.setUseOptimized(True)


# ==========================================================
# CONFIGURACION
# ==========================================================
TARGET_ID  = 0
MARKER_SIZE = 0.6

ANCHO_TRABAJO = 960
ALTO_TRABAJO  = 540


# ==========================================================
# PREPROCESADO
# ==========================================================
# CONCLUSION DE LOS DIAGNOSTICOS:
#   En dron1.mp4 (natural): gris crudo 81.8% vs full 75.0%
#   En DRONLUZ.mp4 (foco) : gris crudo 51.8% vs full  6.8%
#   => En AMBOS casos, gris crudo es mejor o igual.
#
# Por eso, por defecto NO se preprocesa. Las funciones de
# iluminacion y CLAHE se mantienen por si algun dia se necesita
# (amanecer, contraluz fuerte) pero no se aplican.
#
# Si quieres reactivarlas, pon USAR_PREPROCESADO = True y ajusta
# los parametros de abajo.
USAR_PREPROCESADO = False

# --- Parametros de preprocesado (solo si USAR_PREPROCESADO=True) ---
USAR_ILUMINACION = True
ILUM_PIRAMIDE    = True

USAR_CLAHE   = True
CLAHE_CLIP   = 3.0    # 2.0 suave, 4.0 agresivo
CLAHE_TILE   = 8
CLAHE_ESCALA = 0.5

USAR_BILATERAL = False
BILATERAL_D    = 7
BILATERAL_SIGMA_COLOR = 50
BILATERAL_SIGMA_SPACE = 50


# ==========================================================
# FILTRO DE CUADRADOS (desactivado)
# ==========================================================
USAR_FILTRO_CUADRADOS = False


# ==========================================================
# TRACKING
# ==========================================================
USAR_TRACKING = True
RADIO_FIJO    = 500     # radio de busqueda en px (resolucion de trabajo)
RADIO_MIN     = 150
MAX_PERDIDOS  = 3


# ==========================================================
# CALIBRACION (opcional, solo para solvePnP)
# ==========================================================
CAM_MATRIX_FULL = np.array([
    [1656.66,    0.0, 960.0],
    [   0.0, 1656.66, 540.0],
    [   0.0,    0.0,   1.0]
], dtype=np.float32)
DIST_COEFFS = np.zeros((5, 1), dtype=np.float32)

# Resolucion a la que se obtuvo CAM_MATRIX_FULL. main() escalaba la matriz
# con sx = ANCHO_TRABAJO / ancho_original; aqui se hace lo mismo tomando
# esta resolucion como referencia, para que la z no dependa del tamano del
# frame que entregue la maquina de estados.
CAL_RESOLUCION = (1920, 1080)


# ==========================================================
# DETECTOR ARUCO (variante 3)
# ==========================================================
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)


def crear_detector():
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()

    # Variante 3: clave para luz de foco. +16 pp en foco, +0.5 en natural.
    params.adaptiveThreshWinSizeMin = 7   # antes 5. Menos sensible a ruido fino.
    params.adaptiveThreshConstant   = 3   # antes 7. Negros mas profundos.

    # Resto en valores estandar
    params.adaptiveThreshWinSizeMax = 35
    params.adaptiveThreshWinSizeStep = 5
    params.minMarkerPerimeterRate = 0.02
    params.maxMarkerPerimeterRate = 4.0
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 25
    params.cornerRefinementMinAccuracy = 0.03
    params.perspectiveRemovePixelPerCell = 8
    params.perspectiveRemoveIgnoredMarginPerCell = 0.13
    params.errorCorrectionRate = 0.8

    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(ARUCO_DICT, params), "new"
    return params, "old"


detector_full, API_full = crear_detector()


def crear_detector_roi():
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()

    params.adaptiveThreshWinSizeMin = 5
    params.adaptiveThreshWinSizeMax = 21
    params.adaptiveThreshWinSizeStep = 5
    params.adaptiveThreshConstant = 7
    params.minMarkerPerimeterRate = 0.03
    params.maxMarkerPerimeterRate = 4.0
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    params.perspectiveRemovePixelPerCell = 4
    params.perspectiveRemoveIgnoredMarginPerCell = 0.13
    params.errorCorrectionRate = 0.6

    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(ARUCO_DICT, params), "new"
    return params, "old"


detector_roi, API_roi = crear_detector_roi()


def detectar_full(gray):
    if API_full == "new":
        return detector_full.detectMarkers(gray)
    return cv2.aruco.detectMarkers(gray, ARUCO_DICT, parameters=detector_full)


def detectar_roi(gray):
    if API_roi == "new":
        return detector_roi.detectMarkers(gray)
    return cv2.aruco.detectMarkers(gray, ARUCO_DICT, parameters=detector_roi)


# ==========================================================
# PREPROCESADO (funciones mantenidas, pero solo se aplican
# si USAR_PREPROCESADO = True)
# ==========================================================
CLAHE_OBJ = cv2.createCLAHE(clipLimit=CLAHE_CLIP,
                            tileGridSize=(CLAHE_TILE, CLAHE_TILE))
SUBPIX_CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.05)


def etapa_iluminacion(gray):
    if ILUM_PIRAMIDE:
        small = cv2.resize(gray, None, fx=0.25, fy=0.25,
                           interpolation=cv2.INTER_AREA)
        fondo_small = cv2.GaussianBlur(small, (0, 0), sigmaX=15)
        fondo = cv2.resize(fondo_small, (gray.shape[1], gray.shape[0]),
                           interpolation=cv2.INTER_LINEAR)
        return cv2.divide(gray, fondo, scale=255)
    fondo = cv2.GaussianBlur(gray, (0, 0), sigmaX=51)
    return cv2.divide(gray, fondo, scale=255)


def etapa_clahe(gray):
    if CLAHE_ESCALA < 1.0:
        small = cv2.resize(gray, None, fx=CLAHE_ESCALA, fy=CLAHE_ESCALA,
                           interpolation=cv2.INTER_AREA)
        small = CLAHE_OBJ.apply(small)
        return cv2.resize(small, (gray.shape[1], gray.shape[0]),
                          interpolation=cv2.INTER_LINEAR)
    return CLAHE_OBJ.apply(gray)


def etapa_bilateral(gray):
    if not USAR_BILATERAL:
        return gray
    return cv2.bilateralFilter(gray, BILATERAL_D,
                               BILATERAL_SIGMA_COLOR,
                               BILATERAL_SIGMA_SPACE)


def preprocesar(frame):
    """
    Devuelve (gray_procesado, modo).
    Con USAR_PREPROCESADO=False (recomendado), devuelve gris crudo.
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if not USAR_PREPROCESADO:
        return gray, "crudo"

    g = gray
    if USAR_ILUMINACION:
        g = etapa_iluminacion(g)
    if USAR_CLAHE:
        g = etapa_clahe(g)
    g = etapa_bilateral(g)
    return g, "full"


# ==========================================================
# PIPELINE FULL (busqueda global)
# ==========================================================
def pipeline_full(frame):
    t = {}
    gray_raw = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)  # gris crudo, para subpix

    t0 = time.perf_counter()
    gray_proc, modo = preprocesar(frame)
    t["pre"] = (time.perf_counter() - t0) * 1000.0
    t["modo_pre"] = modo

    t0 = time.perf_counter()
    corners, ids, _ = detectar_full(gray_proc)
    t["det"] = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    if ids is not None and len(ids) > 0:
        corners, ids = refinar_detecciones(gray_proc, gray_raw, corners, ids)
    t["ref"] = (time.perf_counter() - t0) * 1000.0

    t["roi_w"] = 0
    t["roi_h"] = 0

    return corners, ids, t, gray_raw


def refinar_detecciones(gray_proc, gray_raw, corners, ids):
    corners_ref = []
    ids_ref = []
    h, w = gray_proc.shape

    for c, i in zip(corners, ids.flatten()):
        pts = c.reshape(4, 2)
        x0, y0 = pts.min(axis=0).astype(int)
        x1, y1 = pts.max(axis=0).astype(int)
        pad = int(0.3 * max(x1 - x0, y1 - y0))
        x0 = max(0, x0 - pad); y0 = max(0, y0 - pad)
        x1 = min(w, x1 + pad); y1 = min(h, y1 + pad)

        roi_proc = gray_proc[y0:y1, x0:x1]
        if roi_proc.size == 0:
            corners_ref.append(c); ids_ref.append(i); continue

        c2, i2, _ = detectar_full(roi_proc)
        mejor = None
        if i2 is not None and len(i2) > 0:
            ccx, ccy = (x1 - x0) / 2.0, (y1 - y0) / 2.0
            mejor_d = 1e9
            for cc, ii in zip(c2, i2.flatten()):
                if ii != i:
                    continue
                p = cc.reshape(4, 2).mean(axis=0)
                d = (p[0] - ccx) ** 2 + (p[1] - ccy) ** 2
                if d < mejor_d:
                    mejor_d = d
                    mejor = cc

        if mejor is not None:
            mejor_g = mejor.reshape(4, 2) + np.array([x0, y0], dtype=np.float32)
            mejor_g = cv2.cornerSubPix(
                gray_raw,
                mejor_g.astype(np.float32).reshape(-1, 1, 2),
                (7, 7), (-1, -1),
                criteria=SUBPIX_CRIT
            ).reshape(4, 2)
            corners_ref.append(mejor_g.reshape(1, 4, 2))
            ids_ref.append(i)
        else:
            corners_ref.append(c)
            ids_ref.append(i)

    return corners_ref, np.array(ids_ref).reshape(-1, 1)


# ==========================================================
# PIPELINE TRACK
# ==========================================================
def pipeline_track(frame, centro, lado_px, target_id=TARGET_ID):
    t = {}
    h_f, w_f = frame.shape[:2]

    cx, cy = centro
    r = int(max(RADIO_MIN, RADIO_FIJO))
    x0 = max(0, cx - r); y0 = max(0, cy - r)
    x1 = min(w_f, cx + r); y1 = min(h_f, cy + r)

    t["roi_w"] = x1 - x0
    t["roi_h"] = y1 - y0

    if x1 - x0 < 20 or y1 - y0 < 20:
        t["pre"] = t["det"] = t["ref"] = 0.0
        t["modo_pre"] = "roi-vacia"
        return None, None, t, None, None

    # --- Preprocesado: gris crudo de la ROI ---
    # (si USAR_PREPROCESADO, se aplicaria a la ROI sin iluminacion)
    t0 = time.perf_counter()
    roi_bgr = frame[y0:y1, x0:x1]
    gray_roi = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    if USAR_PREPROCESADO and USAR_CLAHE:
        gray_roi = etapa_clahe(gray_roi)
    t["pre"] = (time.perf_counter() - t0) * 1000.0
    t["modo_pre"] = "track"

    t0 = time.perf_counter()
    c2, i2, _ = detectar_roi(gray_roi)
    t["det"] = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    if i2 is None or len(i2) == 0:
        t["ref"] = (time.perf_counter() - t0) * 1000.0
        return None, None, t, None, None

    h_roi, w_roi = gray_roi.shape
    ccx, ccy = w_roi / 2.0, h_roi / 2.0
    mejor, mejor_d = None, 1e9
    for cc, ii in zip(c2, i2.flatten()):
        if ii != target_id:
            continue
        p = cc.reshape(4, 2).mean(axis=0)
        d = (p[0] - ccx) ** 2 + (p[1] - ccy) ** 2
        if d < mejor_d:
            mejor_d, mejor = d, cc

    if mejor is None:
        t["ref"] = (time.perf_counter() - t0) * 1000.0
        return None, None, t, None, None

    # --- Refinamiento subpixel sobre la gris cruda de la ROI ---
    # (la raw de la ROI, no la preprocesada, para bordes naturales)
    gray_raw_roi = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    g_roi = cv2.cornerSubPix(
        gray_raw_roi,
        mejor.reshape(4, 2).astype(np.float32).reshape(-1, 1, 2),
        (7, 7), (-1, -1), criteria=SUBPIX_CRIT
    ).reshape(4, 2)
    g = g_roi + np.array([x0, y0], dtype=np.float32)
    t["ref"] = (time.perf_counter() - t0) * 1000.0

    nuevo_centro = tuple(g.mean(axis=0).astype(int))
    nuevo_lado = float(np.mean([
        np.linalg.norm(g[k] - g[(k + 1) % 4]) for k in range(4)]))

    return [g.reshape(1, 4, 2)], np.array([[target_id]]), t, nuevo_centro, nuevo_lado


# ==========================================================
# POSE
# ==========================================================
def estimate_pose(corners, marker_size, cam_mtx, dist):
    half = marker_size / 2.0
    obj = np.array([
        [-half,  half, 0.0],
        [ half,  half, 0.0],
        [ half, -half, 0.0],
        [-half, -half, 0.0]
    ], dtype=np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners, cam_mtx, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return rvec, tvec


def rot_eul(R):
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        roll  = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw   = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll  = np.arctan2(-R[1, 2], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw   = 0.0
    return np.degrees([roll, pitch, yaw])


# ==========================================================
# ORIENTACION DEL MARCADOR (para alinear con la plataforma)
# ==========================================================
def angulo_marcador(pts):
    """
    Angulo del marcador EN LA IMAGEN, en grados, desde sus esquinas.

    Se mide sobre el borde 0->1 (eje X del marcador). El eje Y de la imagen
    crece hacia abajo, asi que un angulo positivo es un giro horario en
    pantalla. No depende de la calibracion: es geometria sobre los pixeles,
    y por eso es mas fiable que el yaw de solvePnP.
    """
    dx = float(pts[1][0] - pts[0][0])
    dy = float(pts[1][1] - pts[0][1])
    return float(np.degrees(np.arctan2(dy, dx)))


def giro_para_alinear(angulo):
    """
    Giro mas corto que deja al dron paralelo a un eje del marcador.

    Devuelve grados en [-45, 45]: un cuadrado se ve igual cada 90 grados,
    asi que girar 80 no tiene sentido cuando -10 consigue lo mismo.

    OJO CON EL SIGNO: aplicarlo tal cual o invertido depende del convenio
    de yaw del dron. Verificalo EN TIERRA antes de volar.
    """
    return ((float(angulo) + 45.0) % 90.0) - 45.0


# ==========================================================
# DETECTOR PARA LA MAQUINA DE ESTADOS
# ==========================================================
class DetectorAruco:
    """
    Envoltura del pipeline dual para la maquina de estados.

    Guarda el estado de tracking que en el standalone vivia en el bucle de
    main y expone procesar(frame) -> (imagen_anotada, datos).

    El frame se lleva a ANCHO_TRABAJO x ALTO_TRABAJO antes de detectar
    (igual que hacia main) y las coordenadas se devuelven en la escala del
    frame RECIBIDO, para que el controlador de centrado trabaje siempre en
    las mismas unidades que le llegan del resto de detectores.
    """

    def __init__(self, target_id=TARGET_ID, marker_size=MARKER_SIZE,
                 cam_matrix=None, dist_coeffs=None):
        self.target_id = target_id
        self.marker_size = marker_size
        self.cam_matrix = cam_matrix          # None = usar la calibrada
        self.dist_coeffs = (dist_coeffs if dist_coeffs is not None
                            else DIST_COEFFS)

        # Estado de tracking (antes variables del bucle de main)
        self.ultimo_centro = None
        self.ultimo_lado = None
        self.frames_perdidos = 0
        self.modo = "full"
        self.tiempos = {}

        api = "new" if hasattr(cv2.aruco, "ArucoDetector") else "old"
        print(f"[ARUCO] OpenCV {cv2.__version__}, API '{api}', "
              f"marcador {self.marker_size} m, trabajo "
              f"{ANCHO_TRABAJO}x{ALTO_TRABAJO}, preprocesado "
              f"{'ON' if USAR_PREPROCESADO else 'OFF (gris crudo)'}, "
              f"tracking {'ON' if USAR_TRACKING else 'OFF'}")

    # ---------- camara ----------

    def _matriz(self, w, h):
        """
        Matriz de calibracion escalada a la resolucion (w, h) indicada.

        Es lo mismo que hacia main() con sx = ANCHO_TRABAJO / w_orig, pero
        tomando CAL_RESOLUCION como referencia para que no dependa del
        tamano del frame que entregue la FSM.
        """
        if self.cam_matrix is not None:
            return self.cam_matrix
        sx = w / float(CAL_RESOLUCION[0])
        sy = h / float(CAL_RESOLUCION[1])
        K = CAM_MATRIX_FULL.copy()
        K[0, 0] *= sx; K[0, 2] *= sx
        K[1, 1] *= sy; K[1, 2] *= sy
        return K

    # ---------- ciclo principal ----------

    def procesar(self, frame, dibujar=True):
        h_in, w_in = frame.shape[:2]
        output = frame.copy() if dibujar else frame
        center_x, center_y = w_in // 2, h_in // 2

        data = {
            "detected": False,
            "cx": None, "cy": None,
            "center_x": center_x, "center_y": center_y,
            "error_x": 0, "error_y": 0,
            "id": None,
            "x": 0.0, "y": 0.0, "z": 0.0,
            "distancia": float("inf"),
            "yaw": 0.0, "roll": 0.0, "pitch": 0.0,
            "angulo": 0.0,
            "giro_sugerido": 0.0,
            "lado_px": 0.0,
            "modo": self.modo,
            "modo_pre": "",
            "perdidos": self.frames_perdidos,
        }

        # --- Resolucion de trabajo (lo que hacia main al leer el video) ---
        if (w_in, h_in) != (ANCHO_TRABAJO, ALTO_TRABAJO):
            frame_t = cv2.resize(frame, (ANCHO_TRABAJO, ALTO_TRABAJO),
                                 interpolation=cv2.INTER_AREA)
        else:
            frame_t = frame

        # --- Eleccion de pipeline: misma logica que el main original ---
        usar_tracking = (USAR_TRACKING and
                         self.ultimo_centro is not None and
                         self.frames_perdidos < MAX_PERDIDOS)

        corners = ids = None
        t_parcial = None

        if usar_tracking:
            corners, ids, t_parcial, nuevo_centro, nuevo_lado = \
                pipeline_track(frame_t, self.ultimo_centro, self.ultimo_lado,
                               target_id=self.target_id)
            if corners is not None:
                self.modo = "track"
                self.ultimo_centro = nuevo_centro
                self.ultimo_lado = nuevo_lado
                self.frames_perdidos = 0
            else:
                self.frames_perdidos += 1
                self.modo = f"track(miss {self.frames_perdidos})"
                if self.frames_perdidos >= MAX_PERDIDOS:
                    corners, ids, t_parcial, _ = pipeline_full(frame_t)
                    self.modo = "full(fallback)"
                    self.frames_perdidos = 0
        else:
            corners, ids, t_parcial, _ = pipeline_full(frame_t)
            self.modo = "full"

        self.tiempos = t_parcial or {}
        data["modo"] = self.modo
        data["modo_pre"] = self.tiempos.get("modo_pre", "")
        data["perdidos"] = self.frames_perdidos

        if ids is None or len(ids) == 0:
            if dibujar:
                cv2.drawMarker(output, (center_x, center_y), (255, 255, 255),
                               cv2.MARKER_CROSS, 20, 1)
            return output, data

        # K en la resolucion de TRABAJO: es donde estan las esquinas que
        # entran a solvePnP.
        K_trab = self._matriz(ANCHO_TRABAJO, ALTO_TRABAJO)
        # K en la resolucion de ENTRADA: solo para dibujar los ejes sobre
        # la imagen que se devuelve.
        K_in = self._matriz(w_in, h_in)

        # Factores para llevar coordenadas de trabajo -> entrada
        kx = w_in / float(ANCHO_TRABAJO)
        ky = h_in / float(ALTO_TRABAJO)

        for c, i in zip(corners, np.asarray(ids).flatten()):
            if i != self.target_id:
                continue

            pts = c.reshape(4, 2).astype(np.float32)

            rvec, tvec = estimate_pose(pts, self.marker_size,
                                       K_trab, self.dist_coeffs)
            x, y, z = tvec.flatten()
            R, _ = cv2.Rodrigues(rvec)
            roll, pitch, yaw = rot_eul(R)

            ang = angulo_marcador(pts)
            lado = float(np.mean([
                np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]))

            # Estado de tracking: en coordenadas de TRABAJO
            self.ultimo_centro = tuple(pts.mean(axis=0).astype(int))
            self.ultimo_lado = lado
            self.frames_perdidos = 0

            # Salida: en coordenadas del frame RECIBIDO
            cx_in = int(round(pts[:, 0].mean() * kx))
            cy_in = int(round(pts[:, 1].mean() * ky))

            data.update({
                "detected": True,
                "cx": cx_in, "cy": cy_in,
                "error_x": cx_in - center_x,
                "error_y": cy_in - center_y,
                "id": int(i),
                "x": float(x), "y": float(y), "z": float(z),
                "distancia": float(np.linalg.norm(tvec)),
                "yaw": float(yaw), "roll": float(roll), "pitch": float(pitch),
                "angulo": ang,
                "giro_sugerido": giro_para_alinear(ang),
                "lado_px": lado * kx,
            })

            if dibujar:
                pts_in = pts * np.array([kx, ky], dtype=np.float32)
                cv2.aruco.drawDetectedMarkers(output,
                                              [pts_in.reshape(1, 4, 2)],
                                              np.array([[i]]))
                cv2.drawFrameAxes(output, K_in, self.dist_coeffs,
                                  rvec, tvec, self.marker_size * 0.5)
                cv2.circle(output, (cx_in, cy_in), 5, (0, 0, 255), -1)
                cv2.line(output, (center_x, center_y), (cx_in, cy_in),
                         (0, 0, 255), 1)
            break

        if dibujar:
            cv2.drawMarker(output, (center_x, center_y), (255, 255, 255),
                           cv2.MARKER_CROSS, 20, 1)
        return output, data

    # ---------- contrato de datos ----------
    #
    # procesar() devuelve (imagen_anotada, datos). 'datos' es lo que el
    # detector entrega a percepcion.py y de ahi a la maquina de estados:
    #
    #   CENTRO (pixeles del frame RECIBIDO, para el lazo de centrado)
    #     detected    True si se vio el marcador objetivo en este frame
    #     cx, cy      centro del marcador
    #     center_x/y  centro de la imagen
    #     error_x     cx - center_x   (+ = objetivo a la DERECHA)
    #     error_y     cy - center_y   (+ = objetivo ABAJO en la imagen;
    #                                  con gimbal a -90 eso es "atras")
    #     lado_px     lado medio del marcador en pixeles
    #
    #   DISTANCIA (metros, de solvePnP con la matriz calibrada)
    #     z           distancia a lo largo del eje optico. Con el gimbal
    #                 mirando abajo, es la ALTURA sobre el marcador: es el
    #                 valor que usa la fase de descenso.
    #     x, y        desplazamiento lateral y longitudinal en metros
    #     distancia   norma de (x, y, z): distancia en linea recta
    #
    #   ORIENTACION (grados)
    #     angulo          giro del marcador en la IMAGEN, medido sobre sus
    #                     esquinas. NO depende de la calibracion, asi que es
    #                     el mas fiable de los tres.
    #     giro_sugerido   'angulo' plegado a [-45, 45]: el giro mas corto
    #                     para alinear el dron con un eje del marcador.
    #                     Lo consume Dron.alinear_con_marcador().
    #     yaw, roll, pitch  de solvePnP via Rodrigues. Dependen de la
    #                     calibracion; util para diagnostico.
    #
    #   ESTADO (diagnostico, no lo usa el control)
    #     id          id del marcador detectado
    #     modo        'full' | 'track' | 'track(miss N)' | 'full(fallback)'
    #     modo_pre    'crudo' | 'full' | 'track'  (que preprocesado corrio)
    #     perdidos    frames seguidos sin ver el marcador en modo track
    #
    # Sin deteccion, las claves siguen presentes con valores neutros
    # (detected=False, cx/cy=None, z=0.0, distancia=inf), para que quien
    # lo consuma nunca tenga que comprobar si la clave existe.

    def reiniciar_tracking(self):
        """Fuerza una busqueda full en el proximo frame."""
        self.ultimo_centro = None
        self.ultimo_lado = None
        self.frames_perdidos = 0

    def set_target_id(self, nuevo_id, marker_size=None):
        """Cambia el ID del ArUco objetivo. Si cambia, resetea el tracking
        para no arrastrar el centro/lado del marcador anterior.

        marker_size opcional: si se pasa, actualiza tambien el tamaño del
        marcador (util si cada ArUco del escenario tiene un tamaño distinto).
        """
        if marker_size is not None and marker_size != self.marker_size:
            self.marker_size = float(marker_size)
        if self.target_id != nuevo_id:
            self.target_id = int(nuevo_id)
            self.reiniciar_tracking()
            print(f"[ARUCO] target_id -> {self.target_id}  "
                f"marker_size={self.marker_size}")
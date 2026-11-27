#!/usr/bin/env python3

# ==================== GUIA DE AJUSTE ====================
# (parametros CALIBRADOS EN PRUEBAS: cambiar solo re-midiendo)
#
# MODO_CAJA ("negro" | "blanco"):
#   Elige CUAL de las dos cajas fisicas se busca. Cambia a la vez las
#   dimensiones reales, el pipeline de deteccion y todos los umbrales
#   que dependen del color.
#
#     "negro"  -> caja negra 36x55 cm, pipeline de MASCARA (blob solido)
#     "blanco" -> caja blanca 27.8x39.5 cm, pipeline SCHARR (bordes)
#
#   El modo "negro" usa el pipeline de mascara porque la caja es un blob
#   solido oscuro y separarla por umbral+cierre morfologico da contornos
#   limpios. El modo "blanco" usa Scharr porque la caja blanca sobre
#   fondo claro no se separa bien por umbral.
#
# TOL_ASPECT (0.25):
#   Cuanto puede desviarse la proporcion. Subir -> acepta cajas vistas en
#   escorzo fuerte o parcialmente ocluidas, y tambien mas rectangulos que
#   NO son la caja. Bajar -> solo cajas casi frontales.
#
# TOL_ANGULO (15):
#   Escala del error de inclinacion en el score (no es un descarte duro).
#
# N_CANDIDATOS (3): cuantos finalistas se devuelven.
#
# IOU_NMS (0.3): solape maximo para considerar dos detecciones distintas.
#
# AREA_MINIMA_ABS (1000) / AREA_MAXIMA_ABS (1_000_000): piso y techo
#   duros en px2.
#
# USAR_AREA_RELATIVA + FACTOR_AREA_MIN/MAX (0.30 / 3.00):
#   Ventana de area alrededor del candidato MAS GRANDE de cada frame.
#
# --- Parametros del pipeline MASCARA (modo negro) ---
# GAUSS_SIGMA (3.0): suaviza textura de la caja y ruido.
# V_MAX_NEGRO_MASK (70): V maximo para considerar "negro". Subir si la
#   caja sale con brillos; bajar si el piso oscuro se cuela.
# S_MAX_NEGRO_MASK (255): S maximo; con 255 se acepta cualquier saturacion
#   por debajo del V limite (util porque la caja negra puede verse algo
#   azulada/rojiza por balance de blancos).
# CLOSE_KSIZE (15) / OPEN_KSIZE (7): kernels de cierre/apertura de la
#   mascara. El cierre grande funde borde interior y exterior de la caja.
#
# --- Parametros del pipeline SCHARR (modo blanco) ---
# TOL_S_BLANCO (20) / V_MIN_BLANCO (180): filtro del blanco.
# THRESH_BORDES_BLANCO (40): umbral de Scharr.
#
# --- Overrides en runtime (opcionales) ---
# detectar_cajas admite n_candidatos, usar_area_relativa y tol_aspect_mult
# para relajar los filtros en contextos concretos (p.ej. TEST_MULTI_CAJAS
# con gimbal a -45 grados). Los defaults son los de este archivo, asi que
# no afectan a las misiones que no los pasan.
"""
cajas.py - Detector de cajas (negra 36x55 o blanca 27.8x39.5).

Dos pipelines segun el color de la caja:
    MASCARA (negro): umbral HSV + cierre morfologico -> blob solido.
    SCHARR (blanco): filtro HSV + Scharr -> rectangulos rotados.

La FSM llama a detectar_cajas(frame) sin saber cual corre; el modo se
elige con MODO_CAJA arriba del archivo.
"""

import cv2
import numpy as np

from clahe import aplicar_clahe, USAR_CLAHE


# ==================== CONFIGURACION ====================
#
# Para cambiar de caja (blanca <-> negra) basta con cambiar MODO_CAJA.
# No hace falta tocar misiones.py ni mision_imav_3.py.

MODO_CAJA = "blanco"          # "negro" (evento) | "blanco" (pruebas)


# --- Configuracion por modo ---
MODOS_CAJA = {
    "negro": {
        # --- Geometria real (cm) ---
        "ancho_real": 36.0,
        "alto_real":  55.0,
        # --- Pipeline de deteccion ---
        "pipeline": "mascara",
        # --- Parametros del pipeline mascara ---
        "gauss_sigma":       3.0,
        "v_max_negro_mask":  70,
        "s_max_negro_mask":  255,
        "close_ksize":       15,
        "open_ksize":        7,
        # --- Parametros de rectangulos (por pipeline) ---
        "epsilon_frac":      0.02,
        "extent_max":        0.15,
    },
    "blanco": {
        "ancho_real": 27.8,
        "alto_real":  39.5,
        "pipeline": "scharr",
        # --- Parametros del pipeline scharr ---
        "tol_s_blanco":      20,
        "v_min_blanco":      180,
        "thresh_bordes":     40,
        # --- Parametros de rectangulos (por pipeline) ---
        "epsilon_frac":      0.07,
        "extent_max":        0.35,
    },
}


def _cfg(modo=None):
    """Devuelve la configuracion del modo activo (o del que se le pase)."""
    m = MODO_CAJA if modo is None else modo
    if m not in MODOS_CAJA:
        raise ValueError(f"MODO_CAJA desconocido: {m}. "
                         f"Disponibles: {list(MODOS_CAJA)}")
    return MODOS_CAJA[m]


# --- Constantes derivadas del modo activo (para diagnostico y dibujo) ---
_cfg_activa = _cfg()
ANCHO_REAL = _cfg_activa["ancho_real"]
ALTO_REAL  = _cfg_activa["alto_real"]
ASPECT_ESPERADO = max(ANCHO_REAL, ALTO_REAL) / min(ANCHO_REAL, ALTO_REAL)

# --- Parametros independientes del modo (compartidos) ---
TOL_ASPECT = 0.25
TOL_ANGULO = 15

N_CANDIDATOS = 3
IOU_NMS = 0.3

AREA_MINIMA_ABS = 1000
AREA_MAXIMA_ABS = 1_000_000
USAR_AREA_RELATIVA = True
FACTOR_AREA_MIN = 0.30
FACTOR_AREA_MAX = 3.00


# ==================== PIPELINE MASCARA (modo negro) ====================

def segmentar_caja_negra(frame, sigma=None, v_max=None, s_max=None,
                         close_k=None, open_k=None):
    """
    Devuelve (mascara_bin, frame_filtrado) usando el modo activo si no se
    pasan parametros explicitos. La mascara es un blob solido por caja,
    sin borde interior: el cierre grande une el contorno exterior con
    cualquier hueco interno (reflejos, textura).
    """
    cfg = _cfg()
    sigma   = cfg["gauss_sigma"]       if sigma   is None else sigma
    v_max   = cfg["v_max_negro_mask"]  if v_max   is None else v_max
    s_max   = cfg["s_max_negro_mask"]  if s_max   is None else s_max
    close_k = cfg["close_ksize"]       if close_k is None else close_k
    open_k  = cfg["open_ksize"]        if open_k  is None else open_k

    # 1) Suavizado gaussiano
    blur = cv2.GaussianBlur(frame, (0, 0), sigma)

    # 2) Umbral en HSV: solo lo oscuro
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
    bajo = np.array([0, 0, 0])
    alto = np.array([180, s_max, v_max])
    mascara = cv2.inRange(hsv, bajo, alto)

    # 3) Cierre grande: funde borde interior con exterior
    k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                        (close_k, close_k))
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE,
                               k_close, iterations=2)

    # 4) Apertura: quita puntitos del fondo
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                       (open_k, open_k))
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN,
                               k_open, iterations=1)

    filtrado = cv2.bitwise_and(frame, frame, mask=mascara)
    return mascara, filtrado


# ==================== PIPELINE SCHARR (modo blanco) ====================

def filtro_blanco_hsv(frame, tol_s=None, v_min=None):
    """Aisla el blanco de la caja. Independiente de RANGOS_HSV['blanco']."""
    cfg = _cfg()
    tol_s = cfg["tol_s_blanco"] if tol_s is None else tol_s
    v_min = cfg["v_min_blanco"] if v_min is None else v_min

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    bajo = np.array([0,   0,   v_min])
    alto  = np.array([180, tol_s, 255])
    mascara = cv2.inRange(hsv, bajo, alto)

    kernel = np.ones((5, 5), np.uint8)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel, iterations=2)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN,  kernel, iterations=1)

    return cv2.bitwise_and(frame, frame, mask=mascara), mascara


def bordes_sobel(gray, usar_scharr=True, thresh=None):
    """Scharr da mejor respuesta que Sobel en bordes suaves."""
    cfg = _cfg()
    thresh = cfg["thresh_bordes"] if thresh is None else thresh

    if usar_scharr:
        gx = cv2.Scharr(gray, cv2.CV_32F, 1, 0)
        gy = cv2.Scharr(gray, cv2.CV_32F, 0, 1)
    else:
        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)

    magnitud = cv2.magnitude(gx, gy)
    magnitud = cv2.normalize(magnitud, None, 0, 255, cv2.NORM_MINMAX)
    bordes = magnitud.astype(np.uint8)

    _, bordes = cv2.threshold(bordes, thresh, 255, cv2.THRESH_BINARY)

    kernel = np.ones((5, 5), np.uint8)
    bordes = cv2.morphologyEx(bordes, cv2.MORPH_CLOSE, kernel, iterations=2)

    return bordes


# ==================== IoU + NMS ====================

def iou_rotados(rect_a, rect_b):
    """IoU entre dos rectangulos rotados (Sutherland-Hodgman)."""
    box_a = cv2.boxPoints(rect_a).astype(np.float32)
    box_b = cv2.boxPoints(rect_b).astype(np.float32)
    area_a = cv2.contourArea(box_a)
    area_b = cv2.contourArea(box_b)
    if area_a <= 0 or area_b <= 0:
        return 0.0

    def clip_poligono(sujeto, recorte):
        def dentro(p, a, b):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0

        def interseccion(p1, p2, a, b):
            x1, y1 = p1; x2, y2 = p2
            x3, y3 = a;  x4, y4 = b
            den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
            if abs(den) < 1e-9:
                return p2
            px = ((x1 * y2 - y1 * x2) * (x3 - x4) -
                  (x1 - x2) * (x3 * y4 - y3 * x4)) / den
            py = ((x1 * y2 - y1 * x2) * (y3 - y4) -
                  (y1 - y2) * (x3 * y4 - y3 * x4)) / den
            return np.array([px, py], dtype=np.float32)

        salida = list(sujeto)
        for i in range(len(recorte)):
            a = recorte[i]
            b = recorte[(i + 1) % len(recorte)]
            entrada = salida
            salida = []
            if not entrada:
                break
            s = entrada[-1]
            for e in entrada:
                if dentro(e, a, b):
                    if not dentro(s, a, b):
                        salida.append(interseccion(s, e, a, b))
                    salida.append(e)
                elif dentro(s, a, b):
                    salida.append(interseccion(s, e, a, b))
                s = e
        return np.array(salida, dtype=np.float32)

    inter = clip_poligono(box_a, box_b)
    if len(inter) < 3:
        return 0.0
    area_inter = cv2.contourArea(inter)
    area_union = area_a + area_b - area_inter
    if area_union <= 0:
        return 0.0
    return area_inter / area_union


def nms_rotados(candidatos, iou_umbral=IOU_NMS, debug_iou=False):
    """Supresion de no-maximos: el mejor score gana y tapa a los solapados."""
    if not candidatos:
        return []
    cands = sorted(candidatos, key=lambda c: c["score"])
    keep = []
    for c in cands:
        descartar = False
        for k in keep:
            iou = iou_rotados(c["rect"], k["rect"])
            if debug_iou:
                print(f"   IoU cand(score={c['score']:.3f}) vs "
                      f"keep(score={k['score']:.3f}) = {iou:.3f}")
            if iou > iou_umbral:
                descartar = True
                break
        if not descartar:
            keep.append(c)
    return keep


# ==================== DETECCION DE RECTANGULOS ====================

def detectar_rectangulos(frame_bordes, frame_original,
                         area_minima=AREA_MINIMA_ABS,
                         area_maxima=AREA_MAXIMA_ABS,
                         n_candidatos=N_CANDIDATOS,
                         usar_area_relativa=USAR_AREA_RELATIVA,
                         dibujar=True,
                         debug_iou=False,
                         epsilon_factor=None,
                         extent_max=None,
                         tol_aspect_mult=1.0):
    """
    Rectangulos candidatos ordenados por 'score' (menor = mejor).

    epsilon_factor y extent_max dependen del pipeline activo (mascara o
    scharr); si no se pasan, se toman del modo activo.

    tol_aspect_mult multiplica el margen de tolerancia de aspect ratio.
    Con 1.0 se conserva el comportamiento calibrado (default). Subirlo
    (p.ej. 2.0-3.0) relaja el filtro y acepta cajas vistas en escorzo
    fuerte, util para gimbal inclinado (multi-caja).
    """
    cfg = _cfg()
    epsilon_factor = cfg["epsilon_frac"] if epsilon_factor is None else epsilon_factor
    extent_max     = cfg["extent_max"]   if extent_max     is None else extent_max

    contornos, _ = cv2.findContours(frame_bordes,
                                    cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)

    output = frame_original.copy() if dibujar else frame_original
    candidatos_raw = []

    for c in contornos:
        area = cv2.contourArea(c)
        if area < area_minima or area > area_maxima:
            continue

        epsilon = epsilon_factor * cv2.arcLength(c, True)
        approx = cv2.approxPolyDP(c, epsilon, True)

        if not (4 <= len(approx) <= 6):
            continue

        rect = cv2.minAreaRect(approx)
        (cx, cy), (w, h), angulo = rect
        if w == 0 or h == 0:
            continue

        ar = max(w, h) / min(w, h)
        ang = angulo
        if ang > 45:  ang -= 90
        if ang < -45: ang += 90

        extent = area / (w * h)

        error_ar     = abs(ar - ASPECT_ESPERADO) / ASPECT_ESPERADO
        error_angulo = abs(ang) / TOL_ANGULO
        error_extent = abs(1.0 - extent)

        # tol_aspect_mult=1.0 -> umbral original (comportamiento calibrado)
        if error_ar > (TOL_ASPECT / ASPECT_ESPERADO * 2) * tol_aspect_mult:
            continue
        if error_extent > extent_max:
            continue

        score = error_ar + 0.5 * error_angulo + 0.5 * error_extent

        candidatos_raw.append({
            "rect": rect, "ar": ar, "ang": ang, "area": area,
            "extent": extent, "score": score,
            "centro": (int(cx), int(cy)),
            "w": float(w), "h": float(h),
        })

    if usar_area_relativa and len(candidatos_raw) > 0:
        area_ancla = max(c["area"] for c in candidatos_raw)
        a_min = max(area_minima, area_ancla * FACTOR_AREA_MIN)
        a_max = min(area_maxima, area_ancla * FACTOR_AREA_MAX)
        candidatos_raw = [c for c in candidatos_raw
                          if a_min <= c["area"] <= a_max]

    if debug_iou:
        print(f"[DBG] candidatos antes de NMS: {len(candidatos_raw)}")
        for c in candidatos_raw:
            print(f"   area={c['area']:.0f} score={c['score']:.3f} "
                  f"ar={c['ar']:.2f} ang={c['ang']:.1f} ext={c['extent']:.2f}")

    candidatos_nms = nms_rotados(candidatos_raw,
                                 iou_umbral=IOU_NMS,
                                 debug_iou=debug_iou)
    mejores = sorted(candidatos_nms, key=lambda c: c["score"])[:n_candidatos]

    if dibujar:
        colores = [(0, 255, 0), (0, 165, 255), (255, 0, 255)]
        for i, cand in enumerate(mejores):
            # np.int32 en vez de np.int0: este ultimo desaparecio en numpy 2.
            box = np.int32(cv2.boxPoints(cand["rect"]))
            color = colores[i % len(colores)]
            cx, cy = cand["centro"]
            cv2.drawContours(output, [box], 0, color, 2)
            cv2.circle(output, (cx, cy), 5, color, -1)
            cv2.putText(output, f"#{i+1}", (cx - 15, cy - 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
            cv2.putText(output, f"AR={cand['ar']:.2f} ang={cand['ang']:.1f}",
                        (cx + 10, cy - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            cv2.putText(output, f"area={cand['area']:.0f} s={cand['score']:.3f}",
                        (cx + 10, cy + 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        cv2.putText(output, f"Detecciones: {len(mejores)}/{n_candidatos}",
                    (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    return output, mejores, candidatos_raw


# ==================== DETECTOR PARA LA FSM ====================

def detectar_cajas(frame, dibujar=True, debug_iou=False,
                   devolver_intermedios=False,
                   n_candidatos=None,
                   usar_area_relativa=None,
                   tol_aspect_mult=1.0):
    """
    Detector de CAJAS para la maquina de estados.

    El color, las dimensiones y el pipeline objetivo vienen de MODO_CAJA:
        "negro"  -> 36x55 cm, pipeline de mascara (blob solido)
        "blanco" -> 27.8x39.5 cm, pipeline Scharr (bordes)

    La FSM no necesita saber nada de esto; llama a detectar_cajas(frame)
    igual en ambos casos.

    Overrides opcionales (default None -> usa constantes del modulo):
        n_candidatos:     cuantos finalistas devolver (default 3)
        usar_area_relativa: si False, no filtra por area relativa al
                            candidato mas grande (util con cajas a
                            distinta distancia, p.ej. multi-caja con
                            gimbal inclinado)
        tol_aspect_mult:  multiplicador del margen de aspect ratio
                            (1.0 = comportamiento calibrado)

    'devolver_intermedios' añade las imagenes de cada etapa (clahe, mascara,
    filtrado, bordes) para depurar en tierra.
    """
    h, w = frame.shape[:2]
    center_x, center_y = w // 2, h // 2

    # Resolver defaults
    n_cand = N_CANDIDATOS if n_candidatos is None else int(n_candidatos)
    uar    = USAR_AREA_RELATIVA if usar_area_relativa is None else bool(usar_area_relativa)

    data = {
        "detected": False,
        "cx": None, "cy": None,
        "center_x": center_x, "center_y": center_y,
        "error_x": 0, "error_y": 0,
        "width": 0, "height": 0, "area": 0,
        "aspect_ratio": 0.0,
        "angulo": 0.0, "extent": 0.0, "score": 0.0,
        "n_candidatos": 0,
        "n_candidatos_max": n_cand,     # cuantos pidio el llamador
        "candidatos": [],
    }

    # 1) CLAHE (modulo compartido)
    frame_clahe = aplicar_clahe(frame) if USAR_CLAHE else frame.copy()

    # 2) Pipeline segun modo
    cfg = _cfg()
    if cfg["pipeline"] == "mascara":
        mascara, frame_filtrado = segmentar_caja_negra(frame_clahe)
        bordes = mascara
    else:   # "scharr"
        frame_filtrado, mascara = filtro_blanco_hsv(frame_clahe)
        gray = cv2.cvtColor(frame_filtrado, cv2.COLOR_BGR2GRAY)
        bordes = bordes_sobel(gray)

    # 3) Detectar (dibuja sobre el frame ORIGINAL, no sobre el de CLAHE)
    output, mejores, _ = detectar_rectangulos(
        bordes, frame,
        n_candidatos=n_cand,
        usar_area_relativa=uar,
        dibujar=dibujar,
        debug_iou=debug_iou,
        tol_aspect_mult=tol_aspect_mult,
    )

    data["n_candidatos"] = len(mejores)
    data["candidatos"] = [
        {"cx": int(c["centro"][0]),
         "cy": int(c["centro"][1]),
         "area": float(c["area"]),
         "ar": float(c["ar"]),
         "ang": float(c["ang"]),
         "score": float(c["score"])}
        for c in mejores
    ]

    if mejores:
        mejor = mejores[0]          # ya vienen ordenados por score
        cx, cy = mejor["centro"]
        data.update({
            "detected": True,
            "cx": cx, "cy": cy,
            "error_x": cx - center_x,
            "error_y": cy - center_y,
            "width": mejor["w"], "height": mejor["h"],
            "area": mejor["area"],
            "aspect_ratio": mejor["ar"],
            "angulo": mejor["ang"],
            "extent": mejor["extent"],
            "score": mejor["score"],
        })

        if dibujar:
            cv2.line(output, (center_x, center_y), (cx, cy), (0, 0, 255), 1)

    if dibujar:
        cv2.drawMarker(output, (center_x, center_y), (255, 255, 255),
                       cv2.MARKER_CROSS, 20, 1)

    if devolver_intermedios:
        data["_intermedios"] = {
            "clahe": frame_clahe, "mascara": mascara,
            "filtrado": frame_filtrado, "bordes": bordes,
        }

    return output, data
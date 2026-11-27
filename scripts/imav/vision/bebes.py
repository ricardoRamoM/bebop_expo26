#!/usr/bin/env python3
"""
bebes.py - Detector de bebes (munecos) por firma de color.   [gimbal -75 / yaw +20]

Adaptado de detector_imav_color_v2 (video "Video Project 6.mp4") al formato
de los modulos de vision: DetectorBebes.procesar(frame) -> (anotado, datos).

Tres firmas independientes, cada una cuenta como UN bebe al confirmarse:
    red    mancha roja saturada
    blue   mancha azul en la mitad baja + contenido claro dentro
    gray   region clara/gris rodeada de oscuro + evidencia rosa dentro

Se conservan del script original:
    - el CROP (ahora en fraccion del frame, para cualquier resolucion)
    - la VENTANA TEMPORAL (ahora relativa a reiniciar(), no al video)
    - el filtro temporal: >=5 hits en 10 frames, >=2 en los ultimos 3,
      y mediana de score >= 0.50. Una vez confirmada, la firma no se
      "desconfirma".

Los umbrales en pixeles (w/h minimos, kernels) se afinaron sobre el video
original; aqui se escalan por W_frame / 1920 para que valgan igual con el
frame reducido a ANCHO_PROCESO. Los umbrales de AREA ya eran relativos.
"""

import time
from collections import deque

import cv2
import numpy as np


# ==================== RECORTE ====================
# Heredado de la grabacion de pantalla (interfaz de la app alrededor del
# stream). OJO: en el stream en vivo NO hay interfaz, asi que el crop
# recorta ~10% de imagen real por lado. USAR_CROP = False para verlo todo.
USAR_CROP = True
CROP_PX = (185, 125, 1779, 1021)   # x1, y1, x2, y2 en el video original
CROP_REF = (1920, 1080)            # resolucion ASUMIDA del video original


# ==================== VENTANA TEMPORAL ====================
# Segundos desde reiniciar() (= desde que pulsas la tecla). El gimbal tarda
# ~2.5 s en llegar a -75/+20, asi que empezar a los 4.5 s es seguro.
# T_ACTIVO_FIN = None -> detecta sin limite hasta salir del test.
T_ACTIVO_INICIO = 4.5
T_ACTIVO_FIN = 8.8


# ==================== FILTRO TEMPORAL ====================
TEMPORAL_WINDOW = 10
MIN_HITS_TO_CONFIRM = 5            # >= 5 apariciones en los ultimos 10
MIN_RECENT_HITS = 2                # >= 2 en los ultimos 3
SCORE_MEDIANA_MIN = 0.50

FIRMAS = ("red", "gray", "blue")


# ==================== UTILIDADES ====================

def _k(size, escala):
    """Kernel escalado: impar y >= 3. 0 / None desactiva la operacion."""
    if not size:
        return 0
    k = max(3, int(round(size * escala)))
    return k if k % 2 == 1 else k + 1


def clean_mask(mask, open_size=5, close_size=13):
    if open_size:
        ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                        (open_size, open_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, ker)
    if close_size:
        ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                        (close_size, close_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, ker)
    return mask


def expand_box(box, frame_w, frame_h, pad_x=0.20, pad_y=0.25):
    x, y, w, h = box
    dx, dy = int(w * pad_x), int(h * pad_y)
    x1, y1 = max(0, x - dx), max(0, y - dy)
    x2, y2 = min(frame_w, x + w + dx), min(frame_h, y + h + dy)
    return (x1, y1, x2 - x1, y2 - y1)


def support_features(frame, box):
    """Evidencia secundaria dentro de la caja: fraccion clara y rosa."""
    x, y, w, h = box
    H, W = frame.shape[:2]
    roi = frame[max(0, y):min(H, y + h), max(0, x):min(W, x + w)]
    if roi.size == 0:
        return {"light_fraction": 0.0, "pink_fraction": 0.0}

    hue, sat, val = cv2.split(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV))

    light = (sat < 100) & (val > 80)
    pink = ((((hue >= 165) & (hue <= 179)) | (hue <= 5))
            & (sat >= 25) & (sat <= 170) & (val >= 70))

    return {"light_fraction": float(np.mean(light)),
            "pink_fraction": float(np.mean(pink))}


# ==================== DETECTOR POR FRAME ====================

def detect_color_signatures(frame, escala=1.0):
    """Detecciones crudas de UN frame (sin filtro temporal).

    escala = pixeles de este frame por pixel del video original de 1920.
    Devuelve [{"signature", "box", "score"}] con box en coords de 'frame'.
    """
    frame_h, frame_w = frame.shape[:2]
    frame_area = float(frame_h * frame_w)
    e = escala

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    detections = []

    # ------------------------------------------------------------
    # 1. ROJO
    # ------------------------------------------------------------
    red_mask = ((((hue <= 7) | (hue >= 170)) & (sat >= 160) & (val >= 45))
                .astype(np.uint8) * 255)
    red_mask = clean_mask(red_mask, _k(5, e), _k(15, e))
    contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    red_candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not (0.0015 <= area / frame_area <= 0.03):
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if w < 45 * e or h < 35 * e:
            continue
        red_candidates.append((area, (x, y, w, h)))

    if red_candidates:
        area, box = max(red_candidates, key=lambda it: it[0])
        box = expand_box(box, frame_w, frame_h, pad_x=0.28, pad_y=0.45)
        score = min(1.0, (area / frame_area) / 0.007)
        detections.append({"signature": "red", "box": box, "score": score})

    # ------------------------------------------------------------
    # 2. AZUL (tamano + posicion abajo + contenido claro dentro)
    # ------------------------------------------------------------
    blue_mask = (((hue >= 100) & (hue <= 130) & (sat >= 120) & (val >= 40))
                 .astype(np.uint8) * 255)
    blue_mask = clean_mask(blue_mask, _k(5, e), _k(15, e))
    contours, _ = cv2.findContours(blue_mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    blue_candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        area_ratio = area / frame_area
        if not (0.003 <= area_ratio <= 0.05):
            continue
        x, y, w, h = cv2.boundingRect(contour)

        # El objetivo azul del video aparece abajo (se deja tal cual)
        if (y + h / 2) <= 0.55 * frame_h:
            continue
        if w < 70 * e or h < 70 * e:
            continue

        box = expand_box((x, y, w, h), frame_w, frame_h,
                         pad_x=0.18, pad_y=0.18)
        support = support_features(frame, box)
        if support["light_fraction"] < 0.12:
            continue

        score = (0.65 * min(1.0, area_ratio / 0.007)
                 + 0.35 * min(1.0, support["light_fraction"] / 0.22))
        blue_candidates.append((score, box))

    if blue_candidates:
        score, box = max(blue_candidates, key=lambda it: it[0])
        detections.append({"signature": "blue", "box": box,
                           "score": min(1.0, score)})

    # ------------------------------------------------------------
    # 3. GRIS / ROSA (claro, rodeado de oscuro, con rosa dentro)
    # ------------------------------------------------------------
    gray_mask = (((sat < 120) & (val > 70)).astype(np.uint8) * 255)
    gray_mask = clean_mask(gray_mask, _k(5, e), _k(13, e))
    contours, _ = cv2.findContours(gray_mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    gray_candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        area_ratio = area / frame_area
        if not (0.004 <= area_ratio <= 0.04):
            continue
        x, y, w, h = cv2.boundingRect(contour)
        aspect_ratio = w / max(h, 1)

        if w < 100 * e or h < 85 * e:
            continue
        if not (0.45 <= aspect_ratio <= 2.5):
            continue
        if y <= max(1, int(round(5 * e))):
            continue
        if w > 0.40 * frame_w or h > 0.45 * frame_h:
            continue

        # Contexto oscuro alrededor
        pad = int(0.25 * max(w, h))
        x1, y1 = max(0, x - pad), max(0, y - pad)
        x2, y2 = min(frame_w, x + w + pad), min(frame_h, y + h + pad)
        dark_ratio = float(np.mean(val[y1:y2, x1:x2] < 70))
        if dark_ratio < 0.24:
            continue

        rh = hue[y:y + h, x:x + w]
        rs = sat[y:y + h, x:x + w]
        rv = val[y:y + h, x:x + w]

        # Evitar confundir con rojo / azul
        red_fraction = float(np.mean(((rh <= 7) | (rh >= 170))
                                     & (rs >= 150) & (rv >= 45)))
        blue_fraction = float(np.mean((rh >= 100) & (rh <= 135)
                                      & (rs >= 100) & (rv >= 35)))
        if red_fraction > 0.12 or blue_fraction > 0.09:
            continue

        box = expand_box((x, y, w, h), frame_w, frame_h,
                         pad_x=0.12, pad_y=0.12)
        support = support_features(frame, box)
        if support["pink_fraction"] < 0.075:
            continue

        base_score = (area_ratio / 0.015) * dark_ratio
        score = (0.65 * min(1.0, base_score)
                 + 0.35 * min(1.0, support["pink_fraction"] / 0.12))
        gray_candidates.append((score, box))

    if gray_candidates:
        score, box = max(gray_candidates, key=lambda it: it[0])
        detections.append({"signature": "gray", "box": box,
                           "score": min(1.0, score)})

    return detections


# ==================== DETECTOR CON ESTADO ====================

class DetectorBebes:
    """Crop + ventana temporal + filtro temporal sobre detect_color_signatures.

    Uso:
        det = DetectorBebes()
        det.reiniciar()                 # al entrar al test (tecla i)
        anotado, datos = det.procesar(frame)
    """

    def __init__(self, t_inicio=T_ACTIVO_INICIO, t_fin=T_ACTIVO_FIN,
                 usar_crop=USAR_CROP, dibujar_panel=True):
        self.t_inicio = t_inicio
        self.t_fin = t_fin
        self.usar_crop = usar_crop
        self.dibujar_panel = dibujar_panel
        self.reiniciar()

    # ---------- estado ----------

    def reiniciar(self):
        """Arranca el reloj de la ventana y borra confirmaciones."""
        self._t0 = time.time()
        self.hit_history = {k: deque(maxlen=TEMPORAL_WINDOW) for k in FIRMAS}
        self.score_history = {k: deque(maxlen=TEMPORAL_WINDOW) for k in FIRMAS}
        self.confirmado = {k: False for k in FIRMAS}
        self.t_confirmacion = {}

    @property
    def total(self):
        return int(sum(self.confirmado.values()))

    def activo(self, t):
        if t < self.t_inicio:
            return False
        return self.t_fin is None or t <= self.t_fin

    # ---------- crop ----------

    def _crop(self, W, H):
        if not self.usar_crop:
            return 0, 0, W, H
        fx, fy = W / CROP_REF[0], H / CROP_REF[1]
        x1 = max(0, int(round(CROP_PX[0] * fx)))
        y1 = max(0, int(round(CROP_PX[1] * fy)))
        x2 = min(W, int(round(CROP_PX[2] * fx)))
        y2 = min(H, int(round(CROP_PX[3] * fy)))
        return x1, y1, x2, y2

    # ---------- filtro temporal (identico al original) ----------

    def _actualizar_filtro(self, por_firma, activo, t):
        for firma in FIRMAS:
            if firma in por_firma:
                self.hit_history[firma].append(1)
                self.score_history[firma].append(por_firma[firma]["score"])
            else:
                self.hit_history[firma].append(0)
                self.score_history[firma].append(0.0)

            positivos = [s for s in self.score_history[firma] if s > 0]
            hits = list(self.hit_history[firma])

            enough_hits = sum(hits) >= MIN_HITS_TO_CONFIRM
            recent_support = sum(hits[-3:]) >= MIN_RECENT_HITS
            stable_score = (len(positivos) >= MIN_HITS_TO_CONFIRM
                            and np.median(positivos) >= SCORE_MEDIANA_MIN)

            if (activo and not self.confirmado[firma]
                    and enough_hits and recent_support and stable_score):
                self.confirmado[firma] = True
                self.t_confirmacion[firma] = t
                print(f"[BEBES] {firma} confirmado a t={t:.2f}s "
                      f"-> total {self.total}")

    # ---------- procesamiento ----------

    def procesar(self, frame):
        t = time.time() - self._t0
        H, W = frame.shape[:2]
        x1, y1, x2, y2 = self._crop(W, H)
        act = self.activo(t)

        dets = []
        if act and x2 > x1 and y2 > y1:
            escala = W / float(CROP_REF[0])
            dets = detect_color_signatures(frame[y1:y2, x1:x2], escala)
            for d in dets:                       # a coords del frame completo
                bx, by, bw, bh = d["box"]
                d["box"] = (bx + x1, by + y1, bw, bh)

        por_firma = {d["signature"]: d for d in dets}
        self._actualizar_filtro(por_firma, act, t)

        anotado = frame.copy()
        self._dibujar(anotado, dets, (x1, y1, x2, y2), act, t)

        # Claves comunes (detected, cx, cy, error_x/y) + las propias
        cx, cy = W // 2, H // 2
        if dets:
            bx, by, bw, bh = max(dets, key=lambda d: d["score"])["box"]
            cx, cy = bx + bw // 2, by + bh // 2

        datos = {
            "detected": bool(dets),
            "cx": cx, "cy": cy,
            "center_x": W // 2, "center_y": H // 2,
            "error_x": cx - W // 2, "error_y": cy - H // 2,
            "total": self.total,
            "confirmados": dict(self.confirmado),
            "hits": {k: int(sum(self.hit_history[k])) for k in FIRMAS},
            "t_confirmacion": dict(self.t_confirmacion),
            "activo": act,
            "t": t,
            "detecciones": dets,
        }
        return anotado, datos

    # ---------- dibujo ----------

    def _dibujar(self, img, dets, crop, act, t):
        H, W = img.shape[:2]
        f = max(0.4, W / 1600.0)                 # escala de texto
        x1, y1, x2, y2 = crop

        if self.usar_crop:
            cv2.rectangle(img, (x1, y1), (x2 - 1, y2 - 1), (128, 128, 128), 1)

        for d in dets:
            x, y, w, h = d["box"]
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(img, f"baby-{d['signature']} {d['score']:.2f}",
                        (x, max(int(30 * f), y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75 * f, (0, 255, 0),
                        2, cv2.LINE_AA)

        if not self.dibujar_panel:
            return

        # Panel arriba a la DERECHA (el HUD suele ir a la izquierda)
        pw, ph = int(430 * f), int(175 * f)
        px = W - pw - int(15 * f)
        py = int(15 * f)
        overlay = img.copy()
        cv2.rectangle(overlay, (px, py), (px + pw, py + ph), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.45, img, 0.55, 0, dst=img)

        if act:
            est = "ACTIVO"
        elif t < self.t_inicio:
            est = f"espera {self.t_inicio - t:.1f}s"
        else:
            est = "ventana cerrada"

        tx = px + int(12 * f)
        ty = py + int(32 * f)
        cv2.putText(img, f"{est}  t={t:.1f}s", (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65 * f, (255, 255, 255), 2)
        ty += int(38 * f)
        cv2.putText(img, f"Bebes: {self.total}", (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.95 * f, (255, 255, 255), 2)
        for firma in FIRMAS:
            ty += int(26 * f)
            hits = int(sum(self.hit_history[firma]))
            ok = "OK" if self.confirmado[firma] else "--"
            cv2.putText(img, f"{firma}: {ok} hits={hits}/{TEMPORAL_WINDOW}",
                        (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55 * f,
                        (255, 255, 255), 2)
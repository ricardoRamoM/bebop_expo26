#!/usr/bin/env python3
"""
ventanas.py - Deteccion de LA ventana de la mision 1 por su MARCO
de color, devolviendo el centro del HUECO por el que se pasa.
Gimbal AL FRENTE.
"""

# ==================== GUIA DE AJUSTE ====================
#
# VENTANA_AREA_MIN_HUECO (1200 px2):
#   Hueco minimo para contar. Subir -> solo ventanas ya cercanas (menos
#   falsos a distancia). Bajar -> las ve desde mas lejos, con mas ruido.
#
# VENTANA_AR_MIN / AR_MAX (0.55 / 1.90):
#   Proporcion admitida del hueco. La roja es 1.0, la azul 1.2; el margen
#   extra es por verlas en angulo. Estrechar -> exige verlas de frente.
#
# VENTANA_EXTENT_MIN (0.55):
#   Que tan "lleno" debe estar el bounding box del hueco. Subir -> solo
#   huecos rectangulares limpios; un brazo cruzando la ventana la mata.
#   Bajar -> tolera oclusiones parciales, acepta huecos irregulares.
#
# MARCO_AREA_MIN (500 px2):
#   Banda minima de color alrededor del hueco para creer que es un marco.
#   Subir -> exige marcos gruesos/cercanos. Bajar -> marcos finos valen.
#
# MARCO_BANDA_MAX_FRAC (0.75):
#   Si la banda es mas del 75% del contorno externo, es una mancha con un
#   agujero, no un marco. Bajar (0.5) -> exige marcos delgados "de
#   verdad"; puede rechazar la ventana vista en angulo muy cerrado.

import cv2
import numpy as np

from colores import (mascara_color, _color_bgr, _datos_base,
                     AREA_MAXIMA_FRACCION)


# --- Ventanas (marco de color con hueco) ---
VENTANA_AREA_MIN_HUECO = 1200   # px2; por debajo esta demasiado lejos
VENTANA_AR_MIN = 0.55           # la roja es 400x400 (1.0), la azul
VENTANA_AR_MAX = 1.90           # 600x500 (1.2); se deja margen por escorzo
VENTANA_EXTENT_MIN = 0.55       # el hueco si debe llenar su bounding box
MARCO_AREA_MIN = 500            # px2 de banda de color alrededor del hueco
MARCO_BANDA_MAX_FRAC = 0.75

# ==================== VENTANAS DE LA MISION 1 ====================

def detectar_ventana(frame, colores=("rojo", "azul"), dibujar=True):
    """
    LA ventana del recorrido, buscada por su MARCO de color.

    Solo hay un gate que atravesar, asi que aqui no hay lista de candidatos
    ni preferencia de color: gana el hueco de mayor area y ya. Si aparecen
    dos, el de mas area es el que esta mas cerca, que es el que toca cruzar
    primero de todos modos.

    La idea central: no se busca un rectangulo de color, se busca un AGUJERO
    rodeado de color. Una lona roja en el piso es una mancha roja enorme y
    llena; una ventana es una banda estrecha de color con un hueco dentro.
    Esa diferencia es la que separa la ventana del fondo, y por eso se usa
    RETR_CCOMP: da los contornos externos y sus huecos emparejados.

    El punto que se devuelve es el centro del HUECO, no el del marco. Para un
    marco simetrico coinciden, pero el hueco ademas da el tamaño del paso
    libre, que es lo que hace falta para decidir si el dron cabe.
    """
    h, w = frame.shape[:2]
    output = frame.copy() if dibujar else frame
    data = _datos_base(frame)
    data.update({
        "color": None,
        "ancho_px": 0, "alto_px": 0, "area": 0.0,
        "aspect_ratio": 0.0,
        "n_candidatos": 0,
    })

    area_total = float(w * h)
    mejor = None

    for color in colores:
        mask = mascara_color(frame, color)
        contornos, jerarquia = cv2.findContours(mask, cv2.RETR_CCOMP,
                                                cv2.CHAIN_APPROX_SIMPLE)
        if jerarquia is None:
            continue
        jerarquia = jerarquia[0]

        for i, cnt in enumerate(contornos):
            padre = jerarquia[i][3]
            if padre < 0:
                continue                      # es marco, no hueco

            area = cv2.contourArea(cnt)
            if area < VENTANA_AREA_MIN_HUECO or area > area_total * AREA_MAXIMA_FRACCION:
                continue

            x, y, bw, bh = cv2.boundingRect(cnt)
            if bw == 0 or bh == 0:
                continue
            ar = float(bw) / bh
            if not (VENTANA_AR_MIN <= ar <= VENTANA_AR_MAX):
                continue
            if area / float(bw * bh) < VENTANA_EXTENT_MIN:
                continue

            # El marco que rodea al hueco tiene que parecer un marco.
            area_marco = cv2.contourArea(contornos[padre])
            banda = area_marco - area
            if banda < MARCO_AREA_MIN:
                continue
            if area_marco <= 0 or banda / area_marco > MARCO_BANDA_MAX_FRAC:
                continue                      # mancha con un hueco, no un marco

            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue

            data["n_candidatos"] += 1
            if dibujar:
                cv2.drawContours(output, [cnt], -1, _color_bgr(color), 2)

            if mejor is None or area > mejor["area"]:
                mejor = {
                    "color": color, "area": area,
                    "cx": int(M["m10"] / M["m00"]),
                    "cy": int(M["m01"] / M["m00"]),
                    "ancho_px": bw, "alto_px": bh, "aspect_ratio": ar,
                }

    if mejor is not None:
        data.update({
            "detected": True,
            "cx": mejor["cx"], "cy": mejor["cy"],
            "error_x": mejor["cx"] - data["center_x"],
            "error_y": mejor["cy"] - data["center_y"],
            "color": mejor["color"],
            "ancho_px": mejor["ancho_px"], "alto_px": mejor["alto_px"],
            "area": mejor["area"],
            "aspect_ratio": mejor["aspect_ratio"],
        })

        if dibujar:
            c = _color_bgr(mejor["color"])
            cv2.circle(output, (mejor["cx"], mejor["cy"]), 8, c, 2)
            cv2.line(output, (data["center_x"], data["center_y"]),
                     (mejor["cx"], mejor["cy"]), c, 1)
            cv2.putText(output,
                        f"{mejor['color']} {mejor['ancho_px']}x{mejor['alto_px']}",
                        (mejor["cx"] + 12, mejor["cy"] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, c, 2, cv2.LINE_AA)

    if dibujar:
        cv2.drawMarker(output, (data["center_x"], data["center_y"]),
                       (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    return output, data




#!/usr/bin/env python3


# ==================== GUIA DE AJUSTE ====================
#
# BARRA_ALARGAMIENTO_MIN (5.0):
#   largo/grueso minimo. Subir -> solo barras claramente alargadas (una
#   barra vista MUY en diagonal puede quedar fuera). Bajar -> acepta
#   objetos menos alargados: mas falsos positivos con rectangulos.
#
# BARRA_LARGO_MIN_PX (120) / BARRA_GRUESO_MIN_PX (3):
#   Tamano minimo en pixeles. Subir el largo -> ignora barras lejanas.
#
# BARRA_ANGULO_MAX (30 grados):
#   Inclinacion maxima respecto a la horizontal. Es EL filtro que separa
#   barras de postes. Subir -> tolera verlas mas de lado (acercandose en
#   diagonal); demasiado alto y un poste inclinado se cuela.
#
# BARRA_GRUESO_MAX_FRAC (0.12):
#   Grosor maximo como fraccion del alto de imagen. Sube si al acercarte
#   mucho la barra "engorda" y se descarta justo antes de cruzarla.
#
# BARRA_APERTURA_H (25):
#   Largo del kernel 1xN que borra los postes. Subir -> exige mas
#   continuidad horizontal (postes gruesos tambien caen); una barra
#   parcialmente tapada puede partirse en dos. Bajar -> postes delgados
#   empiezan a sobrevivir.
#
# MARGEN_BARRA_PX (60):
#   Holgura pedida al librar la barra. Subir -> pasa mas lejos de la
#   barra (mas seguro, necesita mas espacio libre). Bajar -> pasadas mas
#   ajustadas. Recuerda que esta en PIXELES: a mas distancia de la barra,
#   los mismos pixeles son mas centimetros reales.
"""
barras.py - Barras horizontales de la mision 1 y el lado por el que
esquivarlas (rojo=ARRIBA, azul/verde=ABAJO). Gimbal AL FRENTE.
"""

import cv2
import numpy as np

from colores import (mascara_color, _color_bgr, _datos_base,
                     ACCION_POR_COLOR)


# --- Barras ---
BARRA_ALARGAMIENTO_MIN = 5.0    # largo/grueso; los postes verticales caen
BARRA_LARGO_MIN_PX = 120        # por el filtro de angulo, no por este
BARRA_GRUESO_MIN_PX = 3
BARRA_ANGULO_MAX = 30.0         # grados respecto a la horizontal
BARRA_GRUESO_MAX_FRAC = 0.12    # fraccion del alto de la imagen
BARRA_APERTURA_H = 25
MARGEN_BARRA_PX = 60            # holgura pedida al pasar por arriba o abajo

# ==================== BARRAS DE LA MISION 1 ====================

def detectar_barras(frame, colores=("rojo", "azul"), dibujar=True,
                    margen_px=MARGEN_BARRA_PX, separar_postes=True):
    """
    Barras horizontales del recorrido, con el lado por el que esquivarlas.

    Se usa minAreaRect en vez de boundingRect porque una barra vista en
    diagonal tiene un bounding box casi cuadrado: el rectangulo rotado da el
    alargamiento real. El filtro de angulo (BARRA_ANGULO_MAX) es lo que
    descarta los POSTES verticales que sostienen la barra, que son del mismo
    color y saldrian igual de alargados.

    'ajuste_px' es la salida util: cuantos pixeles hay que SUBIR para librar
    la barra. Positivo = subir, negativo = bajar, cero = ya libra con el
    margen pedido. El signo ya tiene incorporado que en la imagen el eje Y
    crece hacia abajo, asi que la mision solo tiene que escalarlo a un
    comando de 'arriba' y no volver a razonar sobre signos.

    Ojo: esto vale con el gimbal AL FRENTE. Con el gimbal abajo, el eje Y de
    la imagen es avance y este calculo no significa nada.
    """
    h, w = frame.shape[:2]
    cx_img, cy_img = w // 2, h // 2
    output = frame.copy() if dibujar else frame
    data = _datos_base(frame)
    data.update({
        "color": None, "accion": None,
        "angulo": 0.0, "grueso_px": 0.0, "largo_px": 0.0,
        "y_superior": 0, "y_inferior": 0,
        "ajuste_px": 0.0, "libre": False,
        "n_barras": 0, "barras": [],
    })

    barras = []
    for color in colores:
        mask = mascara_color(frame, color)
        if separar_postes:
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN,
                np.ones((1, BARRA_APERTURA_H), np.uint8))
        contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                        cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contornos:
            if cv2.contourArea(cnt) < BARRA_LARGO_MIN_PX * BARRA_GRUESO_MIN_PX:
                continue

            (rcx, rcy), (rw, rh), ang = cv2.minAreaRect(cnt)
            largo, grueso = max(rw, rh), min(rw, rh)
            if grueso < BARRA_GRUESO_MIN_PX or largo < BARRA_LARGO_MIN_PX:
                continue
            if grueso > h * BARRA_GRUESO_MAX_FRAC:
                continue                      # demasiado gruesa: es el piso
            if largo / grueso < BARRA_ALARGAMIENTO_MIN:
                continue

            # Angulo del lado LARGO respecto a la horizontal, en [-90, 90).
            if rw < rh:
                ang += 90.0
            ang = (ang + 90.0) % 180.0 - 90.0
            if abs(ang) > BARRA_ANGULO_MAX:
                continue                      # es un poste, no una barra

            caja = cv2.boxPoints(cv2.minAreaRect(cnt))
            ys = caja[:, 1]
            y_sup, y_inf = int(ys.min()), int(ys.max())

            accion = ACCION_POR_COLOR.get(color)
            if accion == "arriba":
                # Hay que quedar por encima: el borde superior de la barra
                # debe verse al menos 'margen' por DEBAJO del centro.
                ajuste = max(0.0, cy_img - (y_sup - margen_px))
            elif accion == "abajo":
                # Hay que quedar por debajo: el borde inferior debe verse al
                # menos 'margen' por ENCIMA del centro.
                ajuste = -max(0.0, (y_inf + margen_px) - cy_img)
            else:
                ajuste = 0.0

            barras.append({
                "color": color, "accion": accion,
                "cx": int(rcx), "cy": int(rcy),
                "angulo": float(ang),
                "largo_px": float(largo), "grueso_px": float(grueso),
                "y_superior": y_sup, "y_inferior": y_inf,
                "ajuste_px": float(ajuste),
                "libre": abs(ajuste) < 1e-6,
                "caja": caja,
            })

            if dibujar:
                c = _color_bgr(color)
                cv2.drawContours(output, [np.int32(caja)], -1, c, 2)

    data["n_barras"] = len(barras)
    data["barras"] = [{k: v for k, v in b.items() if k != "caja"}
                      for b in barras]

    if barras:
        # La mas larga es la mas cercana: es la que hay que librar primero.
        barras.sort(key=lambda b: b["largo_px"], reverse=True)
        mejor = barras[0]

        data.update({
            "detected": True,
            "cx": mejor["cx"], "cy": mejor["cy"],
            "error_x": mejor["cx"] - cx_img,
            "error_y": mejor["cy"] - cy_img,
            "color": mejor["color"], "accion": mejor["accion"],
            "angulo": mejor["angulo"],
            "grueso_px": mejor["grueso_px"], "largo_px": mejor["largo_px"],
            "y_superior": mejor["y_superior"],
            "y_inferior": mejor["y_inferior"],
            "ajuste_px": mejor["ajuste_px"],
            "libre": mejor["libre"],
        })

        if dibujar:
            c = _color_bgr(mejor["color"])
            # Linea de holgura: donde tiene que quedar el borde de la barra.
            if mejor["accion"] == "arriba":
                y_lim = mejor["y_superior"] - margen_px
            else:
                y_lim = mejor["y_inferior"] + margen_px
            cv2.line(output, (0, int(y_lim)), (w, int(y_lim)), c, 1)
            estado = "LIBRE" if mejor["libre"] else f"{mejor['ajuste_px']:+.0f}px"
            cv2.putText(output,
                        f"{mejor['color']} -> {mejor['accion']}  {estado}",
                        (10, max(20, mejor["y_superior"] - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2, cv2.LINE_AA)

    if dibujar:
        cv2.line(output, (0, cy_img), (w, cy_img), (255, 255, 255), 1)
        cv2.drawMarker(output, (cx_img, cy_img), (255, 255, 255),
                       cv2.MARKER_CROSS, 20, 1)
    return output, data




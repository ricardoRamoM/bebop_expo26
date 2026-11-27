#!/usr/bin/env python3
"""
clahe.py - Correccion anti-reflejos por ecualizacion adaptativa.

aplicar_clahe(frame)      -> version COLOR (LAB, solo canal L)
aplicar_clahe_gris(gray)  -> version GRIS, mas barata, para el ArUco
"""

# ==================== GUIA DE AJUSTE ====================
#
# CLAHE_CLIP (2.0):
#   Limite de amplificacion de contraste por mosaico.
#   Subir (3.0-4.0) -> mas contraste local: bordes mas marcados dentro de
#   los reflejos, PERO amplifica el ruido de compresion y puede crear
#   bordes falsos que los detectores tomen por candidatos.
#   Bajar (1.0-1.5) -> imagen mas natural, corrige menos los reflejos.
#
# CLAHE_TILE (8):
#   La imagen se divide en TILE x TILE mosaicos.
#   Subir (16) -> mosaicos mas pequenos: correccion mas local, mejor para
#   reflejos puntuales, mas costo de CPU y mas ruido.
#   Bajar (4) -> correccion mas global y suave; un reflejo pequeno puede
#   quedarse sin corregir porque su mosaico lo promedia con zona normal.
import cv2


# --- Anti-reflejos ---
USAR_CLAHE = True
CLAHE_CLIP = 2.0     # 2.0-3.0 tipico. Mas alto = mas contraste local, mas ruido
CLAHE_TILE = 8       # 8x8 tipico. Mas pequeño = mas local (mejor para reflejos)


def aplicar_clahe(frame, clip_limit=CLAHE_CLIP, tile_size=CLAHE_TILE):
    """
    Reduce reflejos / iguala iluminacion local usando CLAHE sobre el canal L
    del espacio LAB. Preserva color mejor que tocar el canal V de HSV.
    """
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=clip_limit,
                            tileGridSize=(tile_size, tile_size))
    l_mejorado = clahe.apply(l)
    lab_mejorado = cv2.merge([l_mejorado, a, b])
    return cv2.cvtColor(lab_mejorado, cv2.COLOR_LAB2BGR)


def aplicar_clahe_gris(gray, clip_limit=CLAHE_CLIP, tile_size=CLAHE_TILE):
    """
    CLAHE directo sobre una imagen YA en escala de grises.

    Para el ArUco: el detector trabaja en gris, asi que convertir a LAB y
    de vuelta seria trabajo tirado. Misma correccion, la mitad del costo.
    """
    clahe = cv2.createCLAHE(clipLimit=clip_limit,
                            tileGridSize=(tile_size, tile_size))
    return clahe.apply(gray)


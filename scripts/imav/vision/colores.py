#!/usr/bin/env python3
"""
colores.py - Rangos HSV, mascaras de color y utilidades compartidas.

Todo lo que ventanas y barras tienen en comun vive aqui, para que la
calibracion de un color se haga en UN solo sitio.
"""

import cv2
import numpy as np


# ==================== FILTRO DE COLOR ====================
#
# El piso de la arena del IMAV es una lona ROJA y bajo la pista hay papel
# tapiz estampado. Es decir: filtrar por color NO basta por si solo, va a
# haber rojo por todas partes. El color sirve para dos cosas distintas:
#
#   1. Descartar candidatos geometricos que no son del color correcto.
#   2. Decidir la ACCION, que es lo mas valioso: la barra roja se pasa por
#      ARRIBA y las azules por ABAJO. El color no es un adorno, es la
#      instruccion.
#
# El trabajo de separar la ventana del piso rojo lo hace la geometria:
# una ventana es un MARCO (region hueca) y una barra es muy alargada.

# Rangos en HSV de OpenCV: H en [0,180], S y V en [0,255].
# El rojo cruza el origen del circulo de tono, por eso lleva dos rangos.
# Ajustalos con el modo 'calibrar' del final de este archivo, con la luz
# real del recinto: el balance de blancos del Mini 3 Pro los mueve.
RANGOS_HSV = {
    "rojo": [((0, 100, 60), (10, 255, 255)),
             ((170, 100, 60), (180, 255, 255))],
    "azul": [((95, 90, 50), (130, 255, 255))],
    # Verde para las pruebas (sustituye a las barras azules del reglamento).
    # Rango generico H 40-85; CALIBRAR con la luz real antes de volar:
    #   python3 percepcion.py <fuente> calibrar verde
    "verde": [((40, 70, 50), (85, 255, 255))],
    # El blanco no se distingue por TONO sino por poca saturacion y mucho
    # brillo, asi que aqui el tono va entero y los que discriminan son el
    # techo de S y el suelo de V. Sobre la lona roja del piso destaca solo.
    "blanco": [((0, 0, 160), (180, 60, 255))],
}

# Que hacer con cada color cuando es una barra. Esto viene del reglamento
# IMAV 2026 mision 1: se vuela POR ENCIMA de la barra roja y POR DEBAJO de
# las dos azules.
ACCION_POR_COLOR = {"rojo": "arriba", "azul": "abajo", "verde": "abajo"}

KERNEL_COLOR = 5             # cierre morfologico de la mascara de color
AREA_MAXIMA_FRACCION = 0.45  # una region mas grande que esto es el piso




def mascara_color(frame, color, cerrar=KERNEL_COLOR):
    """
    Mascara binaria de un color de RANGOS_HSV.

    El desenfoque previo es importante: el stream viene comprimido y los
    bordes de color traen artefactos que, sin suavizar, rompen la mascara
    en trozos y arruinan la deteccion del marco.
    """
    if color not in RANGOS_HSV:
        raise ValueError(f"Color desconocido: {color}. "
                         f"Disponibles: {list(RANGOS_HSV)}")

    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = None
    for bajo, alto in RANGOS_HSV[color]:
        m = cv2.inRange(hsv, np.array(bajo, np.uint8), np.array(alto, np.uint8))
        mask = m if mask is None else cv2.bitwise_or(mask, m)

    if cerrar:
        k = np.ones((cerrar, cerrar), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask


def _color_bgr(color):
    """Color de dibujo, para que lo anotado se lea de un vistazo."""
    return {"rojo": (0, 0, 255), "azul": (255, 0, 0)}.get(color, (0, 255, 255))


def _datos_base(frame):
    """Las claves comunes a todos los detectores de este modulo."""
    h, w = frame.shape[:2]
    return {
        "detected": False,
        "cx": None, "cy": None,
        "center_x": w // 2, "center_y": h // 2,
        "error_x": 0, "error_y": 0,
    }




# ==================== GUIA DE AJUSTE ====================
#
# RANGOS_HSV (por color):
#   H min/max : que tonos cuentan como ese color.
#       Ampliar el rango -> detecta bajo mas iluminaciones, pero empieza a
#       aceptar colores vecinos (naranja como rojo, cian como azul).
#       Estrechar -> mas selectivo, pero una luz calida/fria lo saca del
#       rango y deja de detectar.
#   S min : saturacion minima.
#       Subir -> descarta grises y colores lavados (menos falsos positivos
#       con paredes y sombras). Bajar -> detecta el color aunque este
#       deslavado por luz fuerte, a costa de aceptar casi-grises.
#   V min : brillo minimo.
#       Subir -> ignora zonas oscuras/sombras. Bajar -> detecta el color en
#       penumbra, pero el ruido de compresion en zonas oscuras se cuela.
#
# KERNEL_COLOR (5):
#   Tamano del kernel de apertura+cierre sobre la mascara.
#   Subir -> mascara mas solida, une trozos separados y borra motas mas
#   grandes; pero puede fusionar objetos cercanos y redondear esquinas.
#   Bajar -> conserva detalle fino; la mascara sale mas ruidosa.
#
# AREA_MAXIMA_FRACCION (0.45):
#   Una region de color mayor que esta fraccion de la imagen se considera
#   el piso/fondo, no un objeto. Subir -> permite objetos muy cercanos
#   (que ocupan casi todo el frame). Bajar -> descarta antes el fondo,
#   pero un objeto muy cerca puede ser rechazado.


# ==================== CALIBRADOR DE COLOR ====================

def calibrar_color(fuente, color="rojo"):
    """
    Ajusta los rangos HSV con la imagen real, sin volar.

    Ojo: esto calibra RANGOS_HSV (ventanas y barras). El filtro de blanco de
    las cajas es aparte: TOL_S y V_MIN, ya calibrados en pruebas.
    """
    v = "Calibrador"
    cv2.namedWindow(v, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(v, 900, 600)
    inicial = RANGOS_HSV[color][0]
    blanco = (color == "blanco")

    if blanco:
        controles = (("S max", inicial[1][1], 255),
                     ("V min", inicial[0][2], 255))
    else:
        controles = (("H min", inicial[0][0], 180),
                     ("H max", inicial[1][0], 180),
                     ("S min", inicial[0][1], 255),
                     ("V min", inicial[0][2], 255))
    for nombre, valor, tope in controles:
        cv2.createTrackbar(nombre, v, int(valor), tope, lambda _x: None)

    while True:
        ok, frame = fuente()
        if not ok:
            continue

        if blanco:
            smax = cv2.getTrackbarPos("S max", v)
            vmin = cv2.getTrackbarPos("V min", v)
            RANGOS_HSV[color] = [((0, 0, vmin), (180, smax, 255))]
            titulo = f"blanco: S<{smax}  V>{vmin}"
        else:
            hmin = cv2.getTrackbarPos("H min", v)
            hmax = cv2.getTrackbarPos("H max", v)
            smin = cv2.getTrackbarPos("S min", v)
            vmin = cv2.getTrackbarPos("V min", v)
            RANGOS_HSV[color] = [((hmin, smin, vmin), (hmax, 255, 255))]
            if color == "rojo" and hmin < 20:
                RANGOS_HSV[color].append(((180 - hmax, smin, vmin),
                                          (180, 255, 255)))
            titulo = f"{color}: H {hmin}-{hmax}  S>{smin}  V>{vmin}"

        mask = mascara_color(frame, color)
        lado = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        cv2.putText(lado, titulo, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2, cv2.LINE_AA)
        cv2.imshow(v, np.hstack([frame, lado]))
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            break

    print(f"\nCopia esto en RANGOS_HSV:\n    \"{color}\": {RANGOS_HSV[color]},")
    cv2.destroyAllWindows()
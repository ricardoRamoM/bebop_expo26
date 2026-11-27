#!/usr/bin/env python3
"""
diag_etapas_aruco.py - Mide en QUE ETAPA del pipeline se pierden las
detecciones, sobre el stream real del dron.

No cambia ningun parametro: corre el mismo frame por varias variantes y
cuenta cuantas veces detecta cada una. La comparacion dice donde atacar.

    A) pipeline completo, tal cual esta (preprocesado + mascara + detector)
    B) igual pero SIN la mascara de cuadrados
    C) preprocesado SIN correccion de iluminacion
    D) detector directo sobre el gris crudo, sin preprocesar nada

Como leerlo:
    B >> A   -> la mascara de cuadrados esta borrando el marcador.
                Prueba USAR_FILTRO_CUADRADOS = False en aruco.py
    C >> A   -> la correccion de iluminacion esta estropeando la imagen.
                Prueba USAR_ILUMINACION = False
    D >> A   -> el preprocesado completo perjudica mas de lo que ayuda
    todas ~=  -> el limite es el detector o la calidad de imagen; ahi lo
                que toca es tocar parametros del detector, no el pipeline

Uso:
    python3 diag_etapas_aruco.py                        # MediaMTX
    python3 diag_etapas_aruco.py videos/aruco/dron.mp4  # un video
    python3 diag_etapas_aruco.py --n 600                # cuantos frames

IMPORTANTE: manten el marcador A LA VISTA todo el rato, o los porcentajes
no significan nada.
"""

import os

os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|reorder_queue_size;0"
)
os.environ["OPENCV_LOG_LEVEL"] = "ERROR"

import cv2
import sys
import time
import numpy as np

import aruco as A

URL_MEDIAMTX = "rtsp://127.0.0.1:8554/drone_1"


def arg(nombre, defecto, tipo=str):
    if nombre in sys.argv:
        i = sys.argv.index(nombre)
        if i + 1 < len(sys.argv):
            return tipo(sys.argv[i + 1])
    return defecto


def hay_gstreamer():
    for l in cv2.getBuildInformation().splitlines():
        if "GStreamer" in l:
            return "YES" in l.upper()
    return False


def abrir(fuente):
    if fuente.startswith("rtsp://") and hay_gstreamer():
        p = (f"rtspsrc location={fuente} latency=0 protocols=tcp ! "
             "rtph264depay ! h264parse ! avdec_h264 ! "
             "videoconvert ! appsink drop=true max-buffers=1 sync=false")
        cap = cv2.VideoCapture(p, cv2.CAP_GSTREAMER)
        if cap.isOpened():
            print("[VIDEO] GStreamer")
            return cap
    cap = cv2.VideoCapture(fuente, cv2.CAP_FFMPEG)
    print("[VIDEO] FFmpeg")
    return cap


def hay_target(ids):
    if ids is None or len(ids) == 0:
        return False
    return A.TARGET_ID in np.asarray(ids).flatten().tolist()


def main():
    n_max = arg("--n", 0, int)
    args = [a for a in sys.argv[1:] if not a.startswith("--")
            and not a.replace('.', '').isdigit()]
    fuente = args[0] if args else URL_MEDIAMTX

    cap = abrir(fuente)
    if not cap.isOpened():
        print(f"No se pudo abrir: {fuente}")
        sys.exit(1)

    print()
    print("Manten el ArUco A LA VISTA durante toda la prueba.")
    print("q para terminar y ver el resumen.\n")

    etiquetas = [
        "A pipeline actual",
        "B sin mascara",
        "C sin correccion ilum.",
        "D gris crudo",
    ]
    ok = [0, 0, 0, 0]
    ms = [0.0, 0.0, 0.0, 0.0]
    n = 0
    mask_vacia = 0          # veces que la mascara no hallo ningun cuadrado
    mask_tapa = 0           # veces que la mascara existe y rompe la deteccion

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        n += 1

        gray_crudo = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # --- A: pipeline actual, replicado paso a paso ---
        t0 = time.perf_counter()
        gray = A.preprocesar(frame, iluminacion=True)
        gray_det = gray
        mask, ncand = (None, 0)
        if A.USAR_FILTRO_CUADRADOS:
            mask, ncand = A.mascara_cuadrados_rapida(gray, escala=A.MASK_ESCALA)
            if mask is not None and ncand > 0:
                gray_det = cv2.bitwise_and(gray, gray, mask=mask)
        _, ids_a, _ = A.detectar_full(gray_det)
        ms[0] += (time.perf_counter() - t0) * 1000
        det_a = hay_target(ids_a)
        ok[0] += det_a

        if mask is None or ncand == 0:
            mask_vacia += 1

        # --- B: mismo preprocesado, sin mascara ---
        t0 = time.perf_counter()
        _, ids_b, _ = A.detectar_full(gray)
        ms[1] += (time.perf_counter() - t0) * 1000
        det_b = hay_target(ids_b)
        ok[1] += det_b

        if det_b and not det_a:
            mask_tapa += 1

        # --- C: preprocesado sin correccion de iluminacion ---
        t0 = time.perf_counter()
        gray_c = A.preprocesar(frame, iluminacion=False)
        _, ids_c, _ = A.detectar_full(gray_c)
        ms[2] += (time.perf_counter() - t0) * 1000
        ok[2] += hay_target(ids_c)

        # --- D: sin preprocesar ---
        t0 = time.perf_counter()
        _, ids_d, _ = A.detectar_full(gray_crudo)
        ms[3] += (time.perf_counter() - t0) * 1000
        ok[3] += hay_target(ids_d)

        vista = cv2.resize(frame, (720, 405))
        txt = f"{n}  A:{ok[0]} B:{ok[1]} C:{ok[2]} D:{ok[3]}"
        for c, gr in ((( 0, 0, 0), 4), ((0, 255, 0), 1)):
            cv2.putText(vista, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, c, gr, cv2.LINE_AA)
        cv2.imshow("diagnostico por etapas", vista)

        if n % 30 == 0:
            print(f"  {n:5d} | " + " | ".join(
                f"{e.split()[0]} {100*o/n:5.1f}%" for e, o in zip(etiquetas, ok)))

        if (cv2.waitKey(1) & 0xFF) == ord("q"):
            break
        if n_max and n >= n_max:
            break

    cap.release()
    cv2.destroyAllWindows()

    if not n:
        print("Sin frames.")
        return

    print("\n" + "=" * 62)
    print(f"  Frames analizados: {n}")
    print("=" * 62)
    for e, o, t in zip(etiquetas, ok, ms):
        print(f"  {e:<24} {o:5d}  ({100*o/n:5.1f}%)   {t/n:6.1f} ms")
    print("=" * 62)
    print(f"  Mascara sin candidatos (se ignora): {mask_vacia} "
          f"({100*mask_vacia/n:.1f}%)")
    print(f"  Mascara tapo el marcador          : {mask_tapa} "
          f"({100*mask_tapa/n:.1f}%)")
    print()

    # Diferencia en PUNTOS PORCENTUALES: un umbral relativo (x1.15) se queda
    # corto cuando la base ya es alta. 3 puntos sobre varios cientos de
    # frames es una diferencia real, no ruido.
    UMBRAL_PP = 3.0
    pp = [100.0 * o / n for o in ok]
    base = pp[0]
    print("  LECTURA:")
    if pp[1] - base > UMBRAL_PP:
        print(f"  - La MASCARA de cuadrados cuesta {pp[1]-base:.1f} puntos "
              f"de deteccion.")
        print("    Pon USAR_FILTRO_CUADRADOS = False en aruco.py")
    if pp[2] - base > UMBRAL_PP:
        print(f"  - La CORRECCION DE ILUMINACION cuesta {pp[2]-base:.1f} "
              f"puntos.")
        print("    Pon USAR_ILUMINACION = False en aruco.py")
    if pp[3] - base > UMBRAL_PP:
        print(f"  - El PREPROCESADO completo cuesta {pp[3]-base:.1f} puntos.")
        print("    Prueba USAR_CLAHE = False junto con lo anterior.")
    if max(pp) - base <= UMBRAL_PP:
        print("  - Ninguna variante mejora de forma clara: el limite no esta")
        print("    en el preprocesado. Si necesitas mas tasa, hay que tocar")
        print("    parametros del detector (adaptiveThresh*, errorCorrection)")
        print("    o mejorar la imagen (iluminacion, nitidez del stream).")
    print()


if __name__ == "__main__":
    main()
#!/usr/bin/env python3
"""
calibrar_camara.py - Estima la focal fx de la camara midiendo un ArUco
colocado a una distancia CONOCIDA.

No es una calibracion completa (no estima distorsion ni fy por separado),
pero para centrar y estimar altura con solvePnP es suficiente.

EL PRINCIPIO
    Camara estenopeica:   lado_px = fx * (tamano_real / distancia)
    Despejando:           fx = lado_px * distancia / tamano_real

    fx NO depende del tamano del marcador: puedes calibrar con un ArUco
    pequeno y luego volar con el de 80 cm. Lo que si importa es medir bien
    el lado real y la distancia.

CRITICO: fx depende de la RESOLUCION. Una fx medida a 1280x720 no sirve
tal cual a 960 px. El script anota la resolucion usada y la imprime junto
a la matriz; aruco.py la escala automaticamente.

CRITICO 2: calibra con LA MISMA camara que vas a usar. La del dron, por su
stream, NO la webcam de la laptop: tienen focales distintas.

USO
    python3 calibrar_camara.py                      # stream del dron
    python3 calibrar_camara.py --fuente 0           # webcam
    python3 calibrar_camara.py --fuente video.mp4
    python3 calibrar_camara.py --distancia 2.0 --lado 0.15

PROCEDIMIENTO
    1. Pega el ArUco en una pared, plano y sin arrugas.
    2. Mide con cinta metrica la distancia del LENTE al marcador.
    3. Apunta la camara de frente y centrado (de lado introduce error).
    4. ESPACIO captura una medicion. Toma 8-10 desde la misma distancia.
    5. 'q' termina y muestra el resultado.
"""

import os

os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|reorder_queue_size;0"
)
os.environ["OPENCV_LOG_LEVEL"] = "ERROR"

import cv2
import sys
import numpy as np

# ==================== CONFIGURACION ====================

DISTANCIA_CONOCIDA = 1.0     # m, del lente al marcador. Mide con cinta.
MARKER_SIZE = 0.15           # m, lado real del ArUco de calibracion.
                             # Mide el lado NEGRO exterior, no el papel.
DICCIONARIO = cv2.aruco.DICT_5X5_50
URL_MEDIAMTX = "rtsp://127.0.0.1:8554/drone_1"

# FOV nominal del Mini 3 Pro, para el chequeo de plausibilidad del final.
FOV_NOMINAL_DEG = 82.1

MIN_MEDICIONES = 5           # por debajo de esto el promedio es poco fiable


# ==================== FUENTE DE VIDEO ====================

def hay_gstreamer():
    for linea in cv2.getBuildInformation().splitlines():
        if "GStreamer" in linea:
            return "YES" in linea.upper()
    return False


def abrir(fuente):
    """Abre webcam, archivo o stream. GStreamer para RTSP si esta."""
    if isinstance(fuente, str) and fuente.startswith("rtsp://"):
        if hay_gstreamer():
            pipeline = (
                f"rtspsrc location={fuente} latency=0 protocols=tcp ! "
                "rtph264depay ! h264parse ! avdec_h264 ! "
                "videoconvert ! appsink drop=true max-buffers=1 sync=false"
            )
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            if cap.isOpened():
                print("[VIDEO] GStreamer (drop=true)")
                return cap
        cap = cv2.VideoCapture(fuente, cv2.CAP_FFMPEG)
        print("[VIDEO] FFmpeg")
        return cap

    if isinstance(fuente, str) and fuente.isdigit():
        fuente = int(fuente)
    return cv2.VideoCapture(fuente)


def arg(nombre, defecto, tipo=str):
    if nombre in sys.argv:
        i = sys.argv.index(nombre)
        if i + 1 < len(sys.argv):
            return tipo(sys.argv[i + 1])
    return defecto


# ==================== MAIN ====================

def main():
    distancia = arg("--distancia", DISTANCIA_CONOCIDA, float)
    lado_real = arg("--lado", MARKER_SIZE, float)
    fuente = arg("--fuente", URL_MEDIAMTX)

    cap = abrir(fuente)
    if not cap.isOpened():
        print(f"No se pudo abrir la fuente: {fuente}")
        print("  Dron: levanta MediaMTX y abre el dashboard para que publique.")
        sys.exit(1)

    aruco_dict = cv2.aruco.getPredefinedDictionary(DICCIONARIO)
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict,
                                           cv2.aruco.DetectorParameters())
        detectar = lambda g: detector.detectMarkers(g)
    else:
        params = cv2.aruco.DetectorParameters_create()
        detectar = lambda g: cv2.aruco.detectMarkers(g, aruco_dict,
                                                     parameters=params)

    print()
    print("=" * 60)
    print("  CALIBRACION DE FOCAL POR ARUCO")
    print("=" * 60)
    print(f"  Distancia declarada : {distancia} m")
    print(f"  Lado del marcador   : {lado_real} m")
    print()
    print("  Coloca el marcador a esa distancia EXACTA, de frente.")
    print("  ESPACIO captura una medicion   |   q termina")
    print()

    medidas_px = []
    resolucion = None

    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        if resolucion is None:
            resolucion = (frame.shape[1], frame.shape[0])
            print(f"  Resolucion detectada: {resolucion[0]}x{resolucion[1]}")
            print()

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detectar(gray)

        lado_px = None
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            pts = corners[0].reshape(4, 2)
            lados = [np.linalg.norm(pts[j] - pts[(j + 1) % 4])
                     for j in range(4)]
            lado_px = float(np.mean(lados))
            # Dispersion entre los 4 lados: si es alta, el marcador se ve
            # en perspectiva y la medicion sale sesgada.
            desviacion = float(np.std(lados)) / lado_px * 100.0
        else:
            desviacion = 0.0

        texto = [
            f"Lado: {lado_px:.1f} px" if lado_px else "Sin marcador",
            f"Perspectiva: {desviacion:.1f}%  "
            f"{'(ponte de frente)' if desviacion > 5 else 'OK'}"
            if lado_px else "",
            f"Capturas: {len(medidas_px)}   ESPACIO=capturar  q=terminar",
        ]
        y = 30
        for t in texto:
            if not t:
                continue
            cv2.putText(frame, t, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(frame, t, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 0), 2, cv2.LINE_AA)
            y += 32

        cv2.imshow("Calibracion de focal", frame)

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord(' ') and lado_px is not None:
            medidas_px.append(lado_px)
            print(f"  Captura {len(medidas_px):2d}: {lado_px:7.2f} px"
                  f"   (perspectiva {desviacion:.1f}%)")

    cap.release()
    cv2.destroyAllWindows()

    if not medidas_px:
        print("\nNo se capturo ninguna medicion.")
        sys.exit(1)

    lado_medio = float(np.mean(medidas_px))
    dispersion = float(np.std(medidas_px))
    fx = lado_medio * distancia / lado_real
    w, h = resolucion
    fov_implicado = 2.0 * np.degrees(np.arctan((w / 2.0) / fx))

    print()
    print("=" * 60)
    print("  RESULTADO")
    print("=" * 60)
    print(f"  Mediciones          : {len(medidas_px)}")
    print(f"  Lado medio          : {lado_medio:.2f} px  "
          f"(desv. {dispersion:.2f} px)")
    print(f"  Resolucion          : {w}x{h}")
    print(f"  -> fx estimada      : {fx:.2f} px")
    print(f"  -> FOV implicado    : {fov_implicado:.1f} grados")
    print("=" * 60)

    if len(medidas_px) < MIN_MEDICIONES:
        print(f"  AVISO: solo {len(medidas_px)} mediciones. Toma al menos "
              f"{MIN_MEDICIONES} para que el promedio valga.")
    if dispersion / lado_medio > 0.03:
        print("  AVISO: las mediciones varian mas del 3%. Revisa que el "
              "marcador este quieto, plano y de frente.")
    if abs(fov_implicado - FOV_NOMINAL_DEG) > 10:
        print(f"  AVISO: el FOV implicado ({fov_implicado:.0f} grados) se "
              f"aleja del nominal del Mini 3 Pro ({FOV_NOMINAL_DEG}).")
        print("         Causas tipicas: se calibro con OTRA camara (webcam),")
        print("         la distancia o el lado real estan mal medidos, o el")
        print("         stream recorta/estira la imagen. Verifica antes de")
        print("         confiar en las distancias en metros.")

    print()
    print("  Pega esto en aruco.py:")
    print()
    print(f"    CAL_RESOLUCION = ({w}, {h})")
    print("    CAM_MATRIX_CALIBRADA = np.array([")
    print(f"        [{fx:8.2f},     0.0, {w / 2:7.1f}],")
    print(f"        [     0.0, {fx:8.2f}, {h / 2:7.1f}],")
    print("        [     0.0,      0.0,     1.0]")
    print("    ], dtype=np.float32)")
    print()
    print("  (fy = fx asume pixeles cuadrados, valido en camaras modernas.")
    print("   cx, cy en el centro exacto: suficiente salvo descentrado")
    print("   notable del sensor.)")
    print()

    # Comprobacion inversa: a que distancia diria el sistema que esta el
    # marcador de 0.8 m si lo viera con este mismo lado en pixeles.
    z_080 = fx * 0.8 / lado_medio
    print(f"  Chequeo: con esta fx, un marcador de 0.8 m que se viera de "
          f"{lado_medio:.0f} px estaria a {z_080:.2f} m.")
    print()


if __name__ == "__main__":
    main()
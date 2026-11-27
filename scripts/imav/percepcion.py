#!/usr/bin/env python3
"""
percepcion.py - Punto de entrada del modulo de vision IMAV 2026.

La deteccion vive en modulos independientes; este archivo los agrega y
re-exporta para que mision_imav_3.py siga importando de un solo sitio:

    colores.py    rangos HSV (rojo/azul/verde/blanco), mascaras, calibrador
    clahe.py      anti-reflejos (color y gris)
    cajas.py      detector de cajas blancas          [gimbal ABAJO]
    ventanas.py   ventana de la mision 1 por su marco [gimbal AL FRENTE]
    barras.py     barras horizontales y accion        [gimbal AL FRENTE]
    aruco.py      marcador de la plataforma (0.8 m)   [gimbal ABAJO]
    bebes.py      bebes por firma de color            [gimbal -75 / yaw +20]

Todos los detectores devuelven (imagen_anotada, datos) con las mismas
claves basicas (detected, cx, cy, center_x/y, error_x/y): un solo
controlador de centrado sirve para todos.

Uso standalone (pruebas en tierra):
    python3 percepcion.py [fuente] [modo]     # -h para la ayuda completa
"""

import cv2
import os
import sys


# --- Hacer visible la subcarpeta vision/ como si fuera raiz ---
_DIR_VISION = os.path.join(os.path.dirname(os.path.abspath(__file__)), "vision")
if _DIR_VISION not in sys.path:
    sys.path.insert(0, _DIR_VISION)

# Re-exports: mision_imav_3.py y los scripts de prueba importan de aqui.
from aruco import (DetectorAruco, angulo_marcador, giro_para_alinear,
                   MARKER_SIZE)
from barras import detectar_barras
from bebes import DetectorBebes
from cajas import detectar_cajas, detectar_rectangulos
from clahe import aplicar_clahe, aplicar_clahe_gris
from colores import (RANGOS_HSV, ACCION_POR_COLOR, mascara_color,
                     calibrar_color)
from ventanas import detectar_ventana

# ==================== DESPACHO DE DETECCION ====================

def ejecutar_deteccion(detector, frame, frame_completo, aruco, params=None):
    """Punto unico de despacho de vision.

    Traduce el nombre del detector activo ('caja' | 'aruco' | 'ventana' |
    'barras' | 'bebes' | None) a la llamada concreta y devuelve siempre
    (imagen_anotada, datos) con las claves comunes que espera la FSM.

    Es la UNICA funcion que la FSM necesita llamar para ver el mundo. Si
    añades un detector nuevo, se añade aqui y la FSM no se toca.

    El frame_completo solo lo usa ArUco: su pipeline esta afinado a 1080p
    y si se le pasa el frame ya reescalado a ANCHO_PROCESO falla. El resto
    de detectores trabajan sobre el frame reescalado.

    'bebes' necesita estado (filtro temporal), asi que la instancia de
    DetectorBebes viaja en params["detector_bebes"], igual que ArUco viaja
    como argumento: la FSM es duena del detector y lo reinicia al entrar.
    """
    params = params or {}

    if detector is None:
        return frame, {"detected": False}

# Acepta ambos nombres: "caja" (singular, TEST_CAJAS y CAJAS_SOLO) y
# "cajas" (plural, TEST_MULTI_CAJAS en TECLAS_TEST_VISION).
    if detector in ("caja", "cajas"):
        return detectar_cajas(
            frame,
            n_candidatos=params.get("n_candidatos"),
            usar_area_relativa=params.get("usar_area_relativa"),
            tol_aspect_mult=params.get("tol_aspect_mult", 1.0),
        )

    if detector == "aruco":
        # ArUco corre sobre el frame ORIGINAL y luego se reescala el
        # resultado a la escala de proceso: ver docstring de percepcion.py.
        usar_completo = (frame_completo is not None
                         and frame_completo.shape[1] != frame.shape[1])
        base = frame_completo if usar_completo else frame
        anotado, data = aruco.procesar(base)

        if not usar_completo:
            return anotado, data

        anotado = cv2.resize(anotado, (frame.shape[1], frame.shape[0]),
                             interpolation=cv2.INTER_AREA)
        k = frame.shape[1] / float(base.shape[1])
        data["center_x"] = frame.shape[1] // 2
        data["center_y"] = frame.shape[0] // 2
        if data["detected"]:
            data["cx"] = int(round(data["cx"] * k))
            data["cy"] = int(round(data["cy"] * k))
            data["error_x"] = data["cx"] - data["center_x"]
            data["error_y"] = data["cy"] - data["center_y"]
            data["lado_px"] = data["lado_px"] * k
        return anotado, data

    if detector == "ventana":
        return detectar_ventana(frame)

    if detector == "barras":
        colores = params.get("colores", None)
        if colores is None:
            return detectar_barras(frame)
        return detectar_barras(frame, colores=colores)

    if detector == "bebes":
        det = params.get("detector_bebes")
        if det is None:
            return frame, {"detected": False}
        return det.procesar(frame)

    return frame, {"detected": False}


__all__ = [
    "RANGOS_HSV", "ACCION_POR_COLOR", "mascara_color", "calibrar_color",
    "aplicar_clahe", "aplicar_clahe_gris",
    "detectar_cajas", "detectar_rectangulos",
    "detectar_ventana", "detectar_barras",
    "DetectorAruco", "angulo_marcador", "giro_para_alinear", "MARKER_SIZE",
    "DetectorBebes",
    "ejecutar_deteccion",
]


# ==================== PRUEBA STANDALONE ====================
if __name__ == "__main__":
    def crear_fuente(origen):
        """
        Crea una fuente de frames a partir de diferentes origenes.
        """
        # Caso 1: Camara web
        if origen is None or origen == "camara":
            camara_idx = 0
            cap = cv2.VideoCapture(camara_idx)
            if not cap.isOpened():
                print(f"⚠️ No se pudo abrir la camara web (indice {camara_idx})")
                print("Intentando con camara indice 1...")
                cap = cv2.VideoCapture(1)
                if not cap.isOpened():
                    print("❌ No se encontro ninguna camara web disponible")
                    sys.exit(1)
            leer = cap.read
            liberar = cap.release
            return leer, liberar, "camara_web"

        # Caso 2: indice de camara especifico
        if origen.isdigit():
            camara_idx = int(origen)
            cap = cv2.VideoCapture(camara_idx)
            if not cap.isOpened():
                print(f"❌ No se pudo abrir la camara con indice {camara_idx}")
                print("Camaras disponibles:")
                for i in range(10):
                    test_cap = cv2.VideoCapture(i)
                    if test_cap.isOpened():
                        print(f"  - indice {i}")
                        test_cap.release()
                sys.exit(1)
            leer = cap.read
            liberar = cap.release
            return leer, liberar, f"camara_indice_{camara_idx}"

        # Caso 3: Archivo de imagen
        extensiones_imagen = {'.jpg', '.jpeg', '.png', '.bmp', '.tiff', '.webp'}
        if os.path.isfile(origen) and os.path.splitext(origen)[1].lower() in extensiones_imagen:
            imagen = cv2.imread(origen)
            if imagen is None:
                print(f"❌ No se pudo leer la imagen: {origen}")
                sys.exit(1)

            def leer_imagen():
                return True, imagen.copy()

            def liberar_imagen():
                pass

            return leer_imagen, liberar_imagen, "imagen_fija"

        # Caso 4: Archivo de video
        extensiones_video = {'.mp4', '.avi', '.mov', '.mkv', '.flv', '.wmv'}
        if os.path.isfile(origen) and os.path.splitext(origen)[1].lower() in extensiones_video:
            cap = cv2.VideoCapture(origen)
            if not cap.isOpened():
                print(f"❌ No se pudo abrir el video: {origen}")
                sys.exit(1)

            ret, test_frame = cap.read()
            if not ret:
                print(f"❌ El video no tiene frames legibles: {origen}")
                cap.release()
                sys.exit(1)
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

            def leer_video():
                ret, frame = cap.read()
                if not ret:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    ret, frame = cap.read()
                    if not ret:
                        return False, None
                return True, frame

            return leer_video, cap.release, "archivo_video"

        # Caso 5: URL RTSP
        if origen.startswith(('rtsp://', 'rtmp://', 'http://', 'https://')):
            cap = cv2.VideoCapture(origen, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                print(f"❌ No se pudo abrir la URL: {origen}")
                sys.exit(1)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            return cap.read, cap.release, "stream_rtsp"

        # Caso 6: No se pudo identificar
        print(f"❌ No se pudo identificar la fuente: {origen}")
        print("\n📖 Formatos aceptados:")
        print("  - Camara web: 'camara' o sin argumento")
        print("  - Camara especifica: '0', '1', '2', ...")
        print("  - Imagen: 'ruta/a/imagen.jpg'")
        print("  - Video: 'ruta/a/video.mp4'")
        print("  - URL RTSP: 'rtsp://usuario:pass@ip:puerto/stream'")
        sys.exit(1)

    def mostrar_ayuda():
        print("=" * 60)
        print("📸 SISTEMA DE PERCEPCIÓN IMAV 2026")
        print("=" * 60)
        print("\n📖 USO:")
        print("  python percepcion.py [fuente] [modo] [parametros]")
        print("\n📷 FUENTES DE ENTRADA:")
        print("  (vacio)        -> Camara web por defecto")
        print("  'camara'       -> Camara web por defecto")
        print("  '0', '1', '2'  -> Camara especifica por indice")
        print("  'ruta/imagen.jpg' -> Archivo de imagen")
        print("  'ruta/video.mp4'  -> Archivo de video")
        print("  'rtsp://...'      -> Stream RTSP")
        print("\n🎯 MODOS DE DETECCIÓN:")
        print("  'cajas'    -> Detectar cajas (default)")
        print("  'aruco'        -> Detectar marcadores ArUco")
        print("  'ventana'      -> Detectar ventana de mision 1")
        print("  'barras'       -> Detectar barras horizontales")
        print("  'bebes'        -> Detectar bebes por firma de color")
        print("  'calibrar'     -> Calibrar colores HSV")
        print("\n⚙️ PARÁMETROS ADICIONALES:")
        print("  Para 'calibrar': [color] -> 'rojo', 'azul', 'blanco'")
        print("\n🖱️ CONTROLES DURANTE LA EJECUCIÓN:")
        print("  q  -> Salir")
        print("  c  -> Modo cajas")
        print("  a  -> Modo ArUco")
        print("  v  -> Modo ventana")
        print("  b  -> Modo barras")
        print("  e  -> Modo bebes (reinicia conteo y ventana temporal)")
        print("  p  -> Pausar/reanudar")
        print("  i  -> Ver etapas intermedias (solo modo cajas)")
        print("\n💡 EJEMPLOS:")
        print("  python percepcion.py")
        print("  python percepcion.py camara aruco")
        print("  python percepcion.py 0 ventana")
        print("  python percepcion.py foto.jpg")
        print("  python percepcion.py video.mp4 barras")
        print("  python percepcion.py \"Video Project 6.mp4\" bebes")
        print("  python percepcion.py rtsp://192.168.1.100:554/stream aruco")
        print("=" * 60)

    if len(sys.argv) > 1 and sys.argv[1] in ['-h', '--help', 'ayuda']:
        mostrar_ayuda()
        sys.exit(0)

    os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp"

    fuente_arg = sys.argv[1] if len(sys.argv) > 1 else "camara"
    modo = sys.argv[2] if len(sys.argv) > 2 else "cajas"

    print(f"📡 Intentando abrir fuente: {fuente_arg}")
    leer, liberar, tipo_fuente = crear_fuente(fuente_arg)
    print(f"✅ Fuente abierta correctamente: {tipo_fuente}")

    aruco = DetectorAruco()
    det_bebes = DetectorBebes()   # el reloj de su ventana arranca aqui

    if modo == "calibrar":
        color = sys.argv[3] if len(sys.argv) > 3 else "rojo"
        print(f"\n🔧 Calibrando color: {color}")
        print("Ajusta los deslizadores hasta que la mascara sea correcta")
        print("Presiona 'q' para salir y ver los valores\n")
        calibrar_color(leer, color)
        liberar()
        sys.exit(0)

    print(f"\n📷 Fuente: {tipo_fuente}")
    print(f"🎯 Modo: {modo}")
    print("\n🖱️ Controles:")
    print("  q -> Salir | c -> Cajas | a -> ArUco | e -> Bebes")
    print("  v -> Ventana | b -> Barras | p -> Pausa | i -> Intermedias\n")

    frame_count = 0
    fps = 0
    fps_timer = cv2.getTickCount()
    ANCHO_PROCESO = 960
    ver_intermedias = False
    ultimo_total_bebes = -1

    while True:
        ret, frame = leer()
        if not ret:
            print("⚠️ No se pudo leer el frame, esperando...")
            if tipo_fuente == "camara_web" or tipo_fuente.startswith("camara_indice"):
                cv2.waitKey(100)
                continue
            else:
                print("❌ Fin de la fuente")
                break

        if ANCHO_PROCESO and frame.shape[1] > ANCHO_PROCESO:
            escala = ANCHO_PROCESO / frame.shape[1]
            frame = cv2.resize(frame, None, fx=escala, fy=escala,
                               interpolation=cv2.INTER_AREA)

        frame_count += 1
        if frame_count % 30 == 0:
            fps_timer_now = cv2.getTickCount()
            fps = 30.0 / ((fps_timer_now - fps_timer) / cv2.getTickFrequency())
            fps_timer = fps_timer_now

        if modo == "aruco":
            out, data = aruco.procesar(frame)
            if data["detected"]:
                print(f"\rArUco {data['id']}: err=({data['error_x']},"
                      f"{data['error_y']}) z={data['z']:.2f}m "
                      f"ang={data['angulo']:+.1f} giro={data['giro_sugerido']:+.1f} "
                      f"(yaw solvePnP {data['yaw']:+.1f})", end="")
        elif modo == "ventana":
            out, data = detectar_ventana(frame)
            if data["detected"]:
                print(f"\rVentana {data['color']}: err=({data['error_x']},"
                      f"{data['error_y']}) hueco={data['ancho_px']}x"
                      f"{data['alto_px']} ar={data['aspect_ratio']:.2f} "
                      f"cand={data['n_candidatos']}", end="")
        elif modo == "barras":
            out, data = detectar_barras(frame)
            if data["detected"]:
                print(f"\rBarra {data['color']} -> {data['accion']}: "
                      f"ajuste={data['ajuste_px']:+.0f}px "
                      f"ang={data['angulo']:+.1f} largo={data['largo_px']:.0f} "
                      f"n={data['n_barras']}", end="")
        elif modo == "bebes":
            # Ojo: la ventana temporal corre con reloj real. Con un video
            # que se procesa mas lento/rapido que tiempo real se desfasa.
            out, data = det_bebes.procesar(frame)
            if data["total"] != ultimo_total_bebes:
                ultimo_total_bebes = data["total"]
                estado_firmas = "  ".join(
                    f"{k}:{'OK' if v else '--'}"
                    for k, v in data["confirmados"].items())
                print(f"\nBebes: {data['total']}  |  {estado_firmas}  "
                      f"t={data['t']:.1f}s")
        else:  # modo cajas
            out, data = detectar_cajas(
                frame, devolver_intermedios=ver_intermedias)
            if data["detected"]:
                print(f"\rCaja: err=({data['error_x']},{data['error_y']}) "
                      f"area={data['area']:.0f} AR={data['aspect_ratio']:.2f} "
                      f"ang={data['angulo']:+.1f} score={data['score']:.3f} "
                      f"n={data['n_candidatos']}", end="")
            if ver_intermedias and "_intermedios" in data:
                im = data["_intermedios"]
                cv2.imshow("CLAHE (anti-reflejos)", im["clahe"])
                cv2.imshow("Mascara blanco", im["mascara"])
                cv2.imshow("Filtrado", im["filtrado"])
                cv2.imshow("Bordes Scharr", im["bordes"])

        info_texto = f"{modo.upper()} | FPS: {fps:.1f}"
        cv2.putText(out, info_texto, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 0), 2, cv2.LINE_AA)

        cv2.imshow("Percepcion IMAV", out)

        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            print("\n\n👋 Saliendo...")
            break
        elif k == ord('c'):
            modo = "cajas"
            print(f"\n🎯 Cambiando a modo: cajas")
        elif k == ord('a'):
            modo = "aruco"
            print(f"\n🎯 Cambiando a modo: ArUco")
        elif k == ord('v'):
            modo = "ventana"
            print(f"\n🎯 Cambiando a modo: ventana")
        elif k == ord('b'):
            modo = "barras"
            print(f"\n🎯 Cambiando a modo: barras")
        elif k == ord('e'):
            modo = "bebes"
            det_bebes.reiniciar()
            ultimo_total_bebes = -1
            print(f"\n🎯 Cambiando a modo: bebes (conteo reiniciado)")
        elif k == ord('i'):
            ver_intermedias = not ver_intermedias
            print(f"\n🔍 Etapas intermedias: "
                  f"{'ON' if ver_intermedias else 'OFF'}")
            if not ver_intermedias:
                for w_ in ("CLAHE (anti-reflejos)", "Mascara blanco",
                           "Filtrado", "Bordes Scharr"):
                    cv2.destroyWindow(w_)
        elif k == ord('p'):
            print("\n⏸️ Pausado. Presiona cualquier tecla para continuar...")
            cv2.waitKey(0)
            print("▶️ Reanudado")

    liberar()
    cv2.destroyAllWindows()
    print("✅ Recursos liberados correctamente")
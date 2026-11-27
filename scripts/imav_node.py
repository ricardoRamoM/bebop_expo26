#!/usr/bin/env python3
"""
imav_node.py - Nodo unico del sistema IMAV sobre Bebop 2 (ROS Noetic).

Reemplaza a camera_node.py + throttle.py + bebop_teleop.py (modo automatico):
la vision, la FSM de misiones y el HUD corren en este mismo proceso, y el
dron se comanda a 20 Hz via cmd_vel (bebop_ros.Dron). Todo el teclado entra
por la ventana de OpenCV (no hace falta terminal en modo raw).

Uso:
    roslaunch bebop_expo26 imav.launch
    # o, con el driver ya corriendo:
    rosrun bebop_expo26 imav_node.py

NO lances a la vez start.launch (teleop/throttle/camera_node): dos nodos
publicando en /bebop/cmd_vel se pelean.
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "imav"))   # FSM, percepcion, vision/, HUD

import cv2
import rospy

import bebop_ros as B
import interfaz_3_expo as V            # solo se usa HUD y constantes de video
from misiones_3_expo import Estado
from mision_imav_3_expo import MaquinaEstados


def esperar_primer_frame(lector, timeout=15.0):
    t0 = time.time()
    while time.time() - t0 < timeout and not rospy.is_shutdown():
        frame, _ = lector.leer()
        if frame is not None:
            return True
        time.sleep(0.05)
    return False


def main():
    print("IMAV 2026 - Maquina de estados (Bebop 2 / ROS)\n")

    B.conectar()                                   # rospy.init_node
    lector = B.LectorVideo(B.elegir_fuente())
    lector.start()

    print("Esperando video de /bebop/image_raw ...")
    if not esperar_primer_frame(lector):
        print("Error: no llega imagen. Revisa que bebop_driver este corriendo "
              "y conectado al wifi del Bebop.")
        sys.exit(1)

    dron = B.Dron()
    fsm = MaquinaEstados(dron)
    hud = V.HUD()

    cv2.namedWindow(V.VENTANA, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(V.VENTANA, 960, 540)
    print("\nVentana abierta. Enfocala (clic) y usa las teclas.\n")

    ultimo_seq = -1
    t_ultimo_frame = time.time()
    detenido_por_video = False

    try:
        while not fsm.salir and not rospy.is_shutdown():
            frame, seq = lector.leer()

            if frame is not None and seq != ultimo_seq:
                ultimo_seq = seq
                t_ultimo_frame = time.time()
                detenido_por_video = False

                frame_completo = frame
                if V.ANCHO_PROCESO and frame.shape[1] > V.ANCHO_PROCESO:
                    escala = V.ANCHO_PROCESO / frame.shape[1]
                    frame = cv2.resize(frame, None, fx=escala, fy=escala,
                                       interpolation=cv2.INTER_AREA)

                anotado = fsm.tick(frame, frame_completo)
                cv2.imshow(V.VENTANA, hud.dibujar(anotado, fsm))
            else:
                sin_video = time.time() - t_ultimo_frame

                if sin_video > V.FRAME_VIEJO_DETENER and dron.puede_estar_volando:
                    if not detenido_por_video:
                        print(f"[VIDEO] {sin_video:.1f}s sin imagen nueva; "
                              f"deteniendo el dron.")
                        detenido_por_video = True
                    dron.detener()

                if sin_video > V.SIN_VIDEO_ABORTA and dron.puede_estar_volando:
                    fsm.abortar("perdida de video en vuelo")

                time.sleep(0.005)

            if cv2.getWindowProperty(V.VENTANA, cv2.WND_PROP_VISIBLE) < 1:
                break

            key = cv2.waitKey(1) & 0xFF
            if key != 255:
                if key == ord('h'):
                    print(f"[HUD] {'visible' if hud.toggle() else 'oculto'}")
                else:
                    fsm.procesar_tecla(key)

            if fsm.estado == Estado.FIN:
                fsm.cambiar(Estado.IDLE, "Listo para otra mision")

    except KeyboardInterrupt:
        print("\nCtrl+C")
        if dron.puede_estar_volando:
            print("El dron podria estar en el aire: aterrizando.")
            dron.aterrizaje_emergencia()
            time.sleep(5)

    finally:
        dron.cerrar()
        lector.detener()
        time.sleep(0.3)
        cv2.destroyAllWindows()
        print(f"Cerrado. Frames perdidos: {lector.frames_perdidos}")


if __name__ == "__main__":
    main()

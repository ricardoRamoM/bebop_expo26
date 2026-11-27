#!/usr/bin/env python3
"""
bebop_ros.py - Reemplazo de control_dron.Dron + interfaz (video/conexion)
para Parrot Bebop 2 con ROS Noetic (bebop_autonomy).

Expone la MISMA API que usa la FSM (mision_imav_3_expo.py):
    Dron:        mover, detener, habilitar_sticks, despegar, aterrizar,
                 aterrizaje_emergencia, estado, heading, velocidad*,
                 altura_estimada, iniciar_giro, paso_giro, gimbal_*,
                 preflight, marcar_*, cerrar, ...
    LectorVideo: abierto, start, leer, detener, reconexiones, frames_perdidos
    conectar():  inicia el nodo ROS

percepcion.py, el HUD y la FSM NO cambian (salvo los imports y main).

Lanzar driver antes:
    roslaunch bebop_driver bebop_node.launch
Topics usados (bebop_autonomy):
    pub  /bebop/takeoff /bebop/land (Empty)   /bebop/reset (Empty, corta motores)
    pub  /bebop/cmd_vel (Twist, -1..1)        /bebop/camera_control (Twist, grados)
    sub  /bebop/image_raw
    sub  /bebop/states/ardrone3/PilotingState/{SpeedChanged,AltitudeChanged,
                                               AttitudeChanged,FlyingStateChanged}
    sub  /bebop/states/common/CommonState/BatteryStateChanged
"""

import math
import time
import threading
import signal
import atexit

import numpy as np
import rospy
from std_msgs.msg import Empty
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from bebop_msgs.msg import (Ardrone3PilotingStateSpeedChanged,
                            Ardrone3PilotingStateAltitudeChanged,
                            Ardrone3PilotingStateAttitudeChanged,
                            Ardrone3PilotingStateFlyingStateChanged,
                            CommonCommonStateBatteryStateChanged)
from nav_msgs.msg import Odometry

# ==================== CONSTANTES (equivalentes a control_dron.py) ====================
STICK_HZ = 20
STICK_MAX = 0.20
TIMEOUT_SETPOINT = 1.0
DEBUG_STICK = False

ESCALA_VELOCIDAD = 0.6 # 1.0     # en Bebop cmd_vel ya es -1..1 sobre max_tilt: ajusta
ESCALA_LATERAL = 0.6 # 1.0       # aqui si tus constantes de misiones quedan lentas/rapidas

# --- Aterrizaje de emergencia (descenso lento bloqueante antes de land) ---
V_ATERRIZAJE_LENTO        = 0.30   # stick vertical de bajada (m/s aprox)
ALTURA_ATERRIZAJE_LENTO_M = 0.30   # por debajo de aqui se publica land
T_ATERRIZAJE_LENTO_MAX    = 15.0   # techo del descenso lento (s)

# Signos. Convenio ROS (REP-103): +x adelante, +y IZQUIERDA, +z arriba, +yaw ANTIHORARIO.
# La FSM usa: derecha>0, giro>0 = horario. Se convierten aqui.
INVERTIR_ADELANTE = False
INVERTIR_DERECHA = False
INVERTIR_ARRIBA = False
INVERTIR_GIRO = False

BATERIA_MINIMA = 15
BATERIA_CRITICA = 10
MODO_INTERIOR = True

# Giro por brujula (Bebop: yaw relativo al arranque, sin magnetometro fiable)
V_GIRO_MAX = 0.30
V_GIRO_MIN = 0.10
KP_GIRO = 0.006
TOL_GIRO = 6.0

# Camara virtual (fisheye recortado). Rango real aprox. +-83 deg de tilt.
GIMBAL_ABAJO_DEG = -83.0
GIMBAL_FRENTE_DEG = 0.0
GIMBAL_PITCH_MIN = -83.0
GIMBAL_PITCH_MAX = 17.0
GIMBAL_YAW_MIN = -35.0
GIMBAL_YAW_MAX = 35.0

V_OBJETIVO_DEFECTO = 0.30
KI_VELOCIDAD = 0.08
V_STICK_MIN = 0.06


def normaliza_angulo(a):
    return (a + 180.0) % 360.0 - 180.0


# ==================== CONEXION ====================
def conectar():
    """Inicia el nodo ROS. Devuelve un objeto con stopTelemetryStream()
    para no tocar el main de la FSM."""
    rospy.init_node("imav_fsm", anonymous=False, disable_signals=True)

    class _Conexion:
        def stopTelemetryStream(self):
            pass
    return _Conexion()


def elegir_fuente(dji=None):
    return "/bebop/image_raw"


# ==================== VIDEO ====================
class LectorVideo(threading.Thread):
    """Misma interfaz que interfaz_3_expo.LectorVideo, pero suscrito a ROS.
    Convierte sensor_msgs/Image a BGR sin cv_bridge (evita lios de py3)."""

    def __init__(self, topic="/bebop/image_raw"):
        super().__init__(daemon=True, name="LectorVideoROS")
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self.reconexiones = 0
        self.frames_perdidos = 0
        self._sub = rospy.Subscriber(topic, Image, self._cb,
                                     queue_size=1, buff_size=2 ** 24)

    def _cb(self, msg):
        try:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.encoding in ("bgr8", "rgb8"):
                img = buf.reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    img = img[:, :, ::-1]
                img = np.ascontiguousarray(img)
            elif msg.encoding == "mono8":
                import cv2
                img = cv2.cvtColor(buf.reshape(msg.height, msg.width),
                                   cv2.COLOR_GRAY2BGR)
            else:
                self.frames_perdidos += 1
                return
        except Exception:
            self.frames_perdidos += 1
            return
        with self._lock:
            self._frame = img
            self._seq += 1

    def abierto(self):
        return not rospy.is_shutdown()

    def leer(self):
        with self._lock:
            return self._frame, self._seq

    def detener(self):
        self._sub.unregister()

    def run(self):       # no hace falta hilo: el callback de rospy ya lo es
        pass


# ==================== DRON ====================
class Dron:
    def __init__(self, dji=None):
        self._pos_odom = (0.0, 0.0, 0.0)
        self._yaw_odom_deg = 0.0

        self.en_vuelo = False
        self.despegue_comandado = False
        self._yaw_obj = 0.0
        self._yaw_despegue = None
        self._cierre_en_progreso = False

        self._emergencia_en_progreso = False

        # Telemetria (la rellenan los callbacks)
        self._bateria = 100
        self._vel = (0.0, 0.0, 0.0)
        self._alt = 0.0
        self._yaw_deg = 0.0           # ROS: antihorario
        self._flying_state = "landed"
        self._t_telem = 0.0

        self._lock = threading.Lock()
        self._setpoint = Twist()
        self._t_set = time.time()
        self._activo = False

        self._gimbal_pitch_actual = 0.0
        self._gimbal_yaw_actual = 0.0
        self._stick_v = 0.0
        self._dist_acum = 0.0
        self._t_est = time.time()
        self._h_est = 0.0

        P = "/bebop/"
        self.pub_takeoff = rospy.Publisher(P + "takeoff", Empty, queue_size=1)
        self.pub_land = rospy.Publisher(P + "land", Empty, queue_size=1)
        self.pub_reset = rospy.Publisher(P + "reset", Empty, queue_size=1)
        self.pub_cmd = rospy.Publisher(P + "cmd_vel", Twist, queue_size=1)
        self.pub_cam = rospy.Publisher(P + "camera_control", Twist, queue_size=1)

        S = P + "states/"
        rospy.Subscriber(S + "ardrone3/PilotingState/SpeedChanged",
                         Ardrone3PilotingStateSpeedChanged, self._cb_speed)
        rospy.Subscriber(S + "ardrone3/PilotingState/AltitudeChanged",
                         Ardrone3PilotingStateAltitudeChanged, self._cb_alt)
        rospy.Subscriber(S + "ardrone3/PilotingState/AttitudeChanged",
                         Ardrone3PilotingStateAttitudeChanged, self._cb_att)
        rospy.Subscriber(S + "ardrone3/PilotingState/FlyingStateChanged",
                         Ardrone3PilotingStateFlyingStateChanged, self._cb_fs)
        rospy.Subscriber(S + "common/CommonState/BatteryStateChanged",
                         CommonCommonStateBatteryStateChanged, self._cb_bat)

        rospy.Subscriber("/bebop/odom", Odometry, self._cb_odom)

        # Publicador de cmd_vel con watchdog (equivale a PublicadorStick)
        rospy.Timer(rospy.Duration(1.0 / STICK_HZ), self._tick_stick)

        self._sigint_previo = signal.signal(signal.SIGINT, self._manejar_senal)
        atexit.register(self._cierre_seguro)

    # ---------- callbacks ----------
    def _cb_speed(self, m):
        # Bebop: speedX adelante, speedY derecha, speedZ ABAJO (NED)
        self._vel = (m.speedX, m.speedY, m.speedZ)
        self._t_telem = time.time()

    def _cb_alt(self, m):
        self._alt = m.altitude

    def _cb_att(self, m):
        self._yaw_deg = math.degrees(m.yaw)

    def _cb_fs(self, m):
        self._flying_state = m.state

    def _cb_bat(self, m):
        self._bateria = m.percent

    def _cb_odom(self, msg):
        p = msg.pose.pose.position
        self._pos_odom = (p.x, p.y, p.z)
        # yaw desde quaternion (convenio ROS: + = antihorario)
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._yaw_odom_deg = math.degrees(math.atan2(siny, cosy))

    # ---------- publicador ----------
    def _tick_stick(self, _evt):
        if not self._activo:
            return
        with self._lock:
            sp, viejo = self._setpoint, (time.time() - self._t_set) > TIMEOUT_SETPOINT
        self.pub_cmd.publish(Twist() if viejo else sp)

    def _set(self, x=0.0, y=0.0, z=0.0, yaw=0.0):
        c = lambda v: max(-STICK_MAX, min(STICK_MAX, float(v)))
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z, t.angular.z = c(x), c(y), c(z), c(yaw)
        with self._lock:
            self._setpoint = t
            self._t_set = time.time()
        if DEBUG_STICK:
            print(f"[CMD] x={t.linear.x:+.2f} y={t.linear.y:+.2f} "
                  f"z={t.linear.z:+.2f} yaw={t.angular.z:+.2f}")

    # ---------- telemetria ----------
    def estado(self):
        return {
            "bateria": self._bateria,
            "satelites": 0,
            "heading": self.heading(),
            "modo": self._flying_state,
            "override": False,      # el RC del Bebop no se detecta igual; ver README
            "distancia_casa": 0.0,
            "home_fijado": False,
        }

    def heading(self):
        """Convenio DJI de la FSM: grados, + = horario."""
        return normaliza_angulo(-self._yaw_deg)

    def velocidad(self):
        vx, vy, vz = self._vel
        return vx, vy, vz

    def actualizar_estimaciones(self):
        ahora = time.time()
        dt = min(ahora - self._t_est, 0.2)
        self._t_est = ahora
        vx, vy, _ = self._vel
        self._dist_acum += math.hypot(vx, vy) * dt
        self._h_est = self._alt          # Bebop da altitud directa (ultrasonido/baro)
        return dt

    def reset_estimaciones(self, altura=0.0):
        self._dist_acum = 0.0
        self._stick_v = 0.0
        self._h_est = altura

    def velocidad_vertical(self):
        return self._vel[2]

    def velocidad_horizontal(self):
        return math.hypot(self._vel[0], self._vel[1])

    def altura_estimada(self):
        return self._h_est

    def corregir_altura(self, z_nueva):
        anterior = self._h_est
        self._h_est = float(z_nueva)
        return anterior

    def iniciar_medicion_distancia(self):
        self._dist_acum = 0.0
        self._stick_v = 0.0

    def distancia_recorrida(self):
        return self._dist_acum

    def posicion_odom(self):
        """(x, y, z) en metros, frame odom del Bebop."""
        return self._pos_odom

    def yaw_odom_fsm(self):
        """Yaw de odom en convenio FSM (+ = horario), grados."""
        return normaliza_angulo(-self._yaw_odom_deg)

    # ---------- preflight ----------
    def preflight(self):
        problemas = []
        if time.time() - self._t_telem > 2.0:
            problemas.append("sin telemetria del Bebop (revisa bebop_driver)")
        if self._bateria < BATERIA_MINIMA:
            problemas.append(f"bateria {self._bateria}% (<{BATERIA_MINIMA}%)")
        print(f"[PREFLIGHT] Bateria {self._bateria}%  Estado {self._flying_state}")
        for p in problemas:
            print(f"[PREFLIGHT] PROBLEMA: {p}")
        return (not problemas), problemas

    # ---------- vuelo ----------
    @property
    def puede_estar_volando(self):
        return self.en_vuelo or self.despegue_comandado

    def despegar(self):
        self.despegue_comandado = True
        self.reset_estimaciones(0.0)
        self.gimbal_frente()
        self._yaw_despegue = self.heading()
        print(f"[DRON] Yaw de despegue: {self._yaw_despegue:.1f}")
        self.pub_takeoff.publish(Empty())

    def marcar_en_vuelo(self):
        self.en_vuelo = True

    def aterrizar(self):
        self.detener()
        self._activo = False
        self.pub_land.publish(Empty())

    def descender_hasta_umbral(self, v_desc, altura_umbral, t_max, hz=STICK_HZ):
        """Descenso controlado por cmd_vel hasta altura_umbral o t_max.
        BLOQUEANTE: congela al que llama (FSM o main). Solo para cierre /
        emergencia, nunca desde un tick normal de mision.

        v_desc > 0 (bajada); se aplica como stick vertical negativo via
        mover() para respetar INVERTIR_ARRIBA y ESCALA_VELOCIDAD igual que
        un descenso normal. Lee la altitud del callback de AltitudeChanged
        llamando a actualizar_estimaciones() dentro del bucle (el FSM no
        corre durante la emergencia, asi que hay que refrescar a mano).
        """
        self._activo = True
        t0 = time.time()
        dt = 1.0 / hz
        try:
            while time.time() - t0 < t_max:
                self.actualizar_estimaciones()
                if self._h_est <= altura_umbral:
                    break
                self.mover(arriba=-v_desc)
                time.sleep(dt)
        finally:
            self.detener()
        return self._h_est

    def aterrizaje_emergencia(self, descenso_lento=True):
        """Baja lento por cmd_vel hasta ALTURA_ATERRIZAJE_LENTO_M y luego
        publica land. BLOQUEANTE.

        descenso_lento=False mantiene el comportamiento antiguo (land
        inmediato), util si algun dia se necesita cortar YA (p.ej. abort
        por perdida total de control).
        """
        if self._emergencia_en_progreso:
            return
        self._emergencia_en_progreso = True
        try:
            print("[DRON] ATERRIZAJE DE EMERGENCIA")
            self.detener()

            if (descenso_lento and self.en_vuelo
                    and self._h_est > ALTURA_ATERRIZAJE_LENTO_M):
                print(f"[DRON] Descenso lento desde h~{self._h_est:.2f}m "
                    f"hasta {ALTURA_ATERRIZAJE_LENTO_M:.2f}m "
                    f"(max {T_ATERRIZAJE_LENTO_MAX:.0f}s)...")
                try:
                    self.descender_hasta_umbral(
                        v_desc=V_ATERRIZAJE_LENTO,
                        altura_umbral=ALTURA_ATERRIZAJE_LENTO_M,
                        t_max=T_ATERRIZAJE_LENTO_MAX,
                    )
                except KeyboardInterrupt:
                    # Ctrl+C durante el descenso: no colgar el proceso.
                    # Seguimos al land de aqui abajo para no dejar el dron arriba.
                    print("[DRON] Descenso interrumpido por Ctrl+C; "
                        "publicando land a la altura actual")

            self.pub_cmd.publish(Twist())
            self._activo = False
            self.despegue_comandado = True
            # land, NO reset: reset corta motores en el aire
            for _ in range(3):
                self.pub_land.publish(Empty())
                time.sleep(0.05)
            self.marcar_aterrizado()
        finally:
            self._emergencia_en_progreso = False

    def marcar_aterrizado(self):
        self.en_vuelo = False
        self.despegue_comandado = False
        self._yaw_despegue = None

    # ---------- movimiento ----------
    def habilitar_sticks(self):
        """En Bebop no hay virtual stick que habilitar: solo activa el publicador."""
        self._set()
        self._activo = True
        return "ok"

    def mover(self, adelante=0.0, derecha=0.0, arriba=0.0, giro=0.0):
        if INVERTIR_ADELANTE: adelante = -adelante
        if INVERTIR_DERECHA: derecha = -derecha
        if INVERTIR_ARRIBA: arriba = -arriba
        if INVERTIR_GIRO: giro = -giro
        k = ESCALA_VELOCIDAD
        # ROS: y+ = izquierda -> derecha entra con signo menos; yaw+ = antihorario
        self._set(x=adelante * k,
                  y=-derecha * k * ESCALA_LATERAL,
                  z=arriba * k,
                  yaw=-giro * k)

    def mover_velocidad(self, direccion, v_objetivo=V_OBJETIVO_DEFECTO):
        err = v_objetivo - self.velocidad_horizontal()
        self._stick_v = max(0.0, min(STICK_MAX, self._stick_v + KI_VELOCIDAD * err))
        mag = max(V_STICK_MIN, self._stick_v)
        self.mover(**{k: v * mag for k, v in direccion.items()})
        return mag

    def detener(self):
        self._set()

    # ---------- giro ----------
    def iniciar_giro(self, grados):
        self._yaw_obj = normaliza_angulo(self.heading() + grados)
        print(f"[DRON] Giro -> {self._yaw_obj:.1f}")
        return self._yaw_obj

    def iniciar_giro_relativo(self, delta):
        return self.iniciar_giro(delta)

    def paso_giro(self):
        err = normaliza_angulo(self._yaw_obj - self.heading())
        if abs(err) < TOL_GIRO:
            self.detener()
            return True, err
        mag = min(V_GIRO_MAX, max(V_GIRO_MIN, abs(err) * KP_GIRO))
        self.mover(giro=mag if err > 0 else -mag)
        return False, err

    def volver_a_yaw_despegue(self):
        if self._yaw_despegue is None:
            return False
        self._yaw_obj = normaliza_angulo(self._yaw_despegue)
        return True

    # ---------- camara virtual ----------
    def _cam(self, pitch, yaw):
        t = Twist()
        t.angular.y = pitch      # grados, negativo = abajo
        t.angular.z = yaw        # grados, pan digital
        self.pub_cam.publish(t)

    def gimbal_pitch(self, a):
        a = max(GIMBAL_PITCH_MIN, min(GIMBAL_PITCH_MAX, float(a)))
        self._gimbal_pitch_actual = a
        self._cam(a, self._gimbal_yaw_actual)

    def gimbal_yaw(self, a):
        a = max(GIMBAL_YAW_MIN, min(GIMBAL_YAW_MAX, float(a)))
        self._gimbal_yaw_actual = a
        self._cam(self._gimbal_pitch_actual, a)

    def gimbal_pitch_yaw(self, p, y):
        self._gimbal_pitch_actual = max(GIMBAL_PITCH_MIN, min(GIMBAL_PITCH_MAX, float(p)))
        self._gimbal_yaw_actual = max(GIMBAL_YAW_MIN, min(GIMBAL_YAW_MAX, float(y)))
        self._cam(self._gimbal_pitch_actual, self._gimbal_yaw_actual)

    def gimbal_abajo(self):
        self.gimbal_pitch(GIMBAL_ABAJO_DEG)

    def gimbal_frente(self):
        self.gimbal_pitch(GIMBAL_FRENTE_DEG)

    def gimbal_centrar_yaw(self):
        if self._gimbal_yaw_actual != 0.0:
            self.gimbal_yaw(0.0)

    # ---------- cierre ----------
    def cerrar(self):
        if self.puede_estar_volando:
            self.aterrizaje_emergencia()
            time.sleep(3.0)
        self.detener()
        time.sleep(0.2)
        self._activo = False

    def _manejar_senal(self, signum, frame):
        print("\n[DRON] Senal detectada -> aterrizaje de emergencia")
        self._cierre_seguro()
        signal.signal(signal.SIGINT, self._sigint_previo)
        raise SystemExit(1)

    def _cierre_seguro(self):
        if self._cierre_en_progreso:
            return
        self._cierre_en_progreso = True
        if self.puede_estar_volando:
            self.aterrizaje_emergencia()
        self.cerrar()

    def descender_lento(self, v=-0.15):
        """Descenso controlado por cmd_vel. v negativo = bajar.
        Recordar llamar a self.detener() o self.aterrizar() después."""
        self._activo = True
        self.mover(arriba=v)

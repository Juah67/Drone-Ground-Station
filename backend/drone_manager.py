import json
import math
import os
import re
import socket
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from backend.mavlink_hub import MavlinkTcpHub

try:
    import winreg
except Exception:
    winreg = None

# Añadir BASE_DIR (dronLink incluido) primero, con fallback a MP/1 solo si no existe dronLink local
BASE_DIR = Path(__file__).resolve().parent.parent
SASP_DIR = BASE_DIR.parent.parent
MP1_DIR = BASE_DIR.parent / "1"
if str(BASE_DIR) not in sys.path:
    sys.path.insert(0, str(BASE_DIR))
if not (BASE_DIR / "dronLink").exists() and MP1_DIR.exists() and str(MP1_DIR) not in sys.path:
    sys.path.append(str(MP1_DIR))

try:
    from dronLink.Dron import Dron
    from pymavlink import mavutil
    DRONLINK_AVAILABLE = True
except Exception as exc:
    Dron = None
    mavutil = None
    DRONLINK_AVAILABLE = False
    DRONLINK_IMPORT_ERROR = str(exc)

try:
    import serial.tools.list_ports
    SERIAL_PORTS_AVAILABLE = True
except Exception:
    SERIAL_PORTS_AVAILABLE = False


# Presets de ubicaciones conocidas (DroneLab EETAC Castelldefels, UPC Campus Nord, etc.)
LOCATION_PRESETS = {
    "eetac": {
        "name": "DroneLab EETAC (UPC Castelldefels)",
        "lat": 41.276410,
        "lon": 1.988650,
        "alt_msl": 12.0,
        "heading": 70.0,
    },
    "campnou": {
        "name": "UPC Campus Nord / Zona BCN",
        "lat": 41.380950,
        "lon": 2.122850,
        "alt_msl": 85.0,
        "heading": 0.0,
    },
}

# Descripciones legibles de grupos y parámetros comunes de ArduCopter
PARAM_DESCRIPTIONS = {
    "WPNAV_SPEED": ("Navegación", "cm/s", "Velocidad horizontal objetivo en misiones y modo Guided"),
    "WPNAV_SPEED_UP": ("Navegación", "cm/s", "Velocidad máxima de ascenso en modo automático/Guided"),
    "WPNAV_SPEED_DN": ("Navegación", "cm/s", "Velocidad máxima de descenso en modo automático/Guided"),
    "WPNAV_RADIUS": ("Navegación", "cm", "Radio de aceptación para dar un waypoint por alcanzado"),
    "WPNAV_ACCEL": ("Navegación", "cm/s²", "Aceleración horizontal máxima en navegación automática"),
    "WPNAV_ACCEL_Z": ("Navegación", "cm/s²", "Aceleración vertical máxima en navegación automática"),
    "RTL_ALT": ("Retorno (RTL)", "cm", "Altitud mínima de retorno a casa (0 mantiene altitud actual)"),
    "RTL_ALT_FINAL": ("Retorno (RTL)", "cm", "Altitud final al llegar sobre Home en RTL (0 aterriza)"),
    "RTL_SPEED": ("Retorno (RTL)", "cm/s", "Velocidad horizontal de crucero durante RTL (0 usa WPNAV_SPEED)"),
    "LAND_SPEED": ("Aterrizaje", "cm/s", "Velocidad final de descenso durante la fase de toque en tierra"),
    "LAND_SPEED_HIGH": ("Aterrizaje", "cm/s", "Velocidad inicial de descenso en modo LAND"),
    "PILOT_SPEED_UP": ("Piloto", "cm/s", "Velocidad máxima de ascenso comandada por piloto"),
    "PILOT_SPEED_DN": ("Piloto", "cm/s", "Velocidad máxima de descenso comandada por piloto"),
    "PILOT_TKOFF_ALT": ("Piloto", "cm", "Altitud de despegue por defecto del piloto"),
    "ANGLE_MAX": ("Actitud / Control", "cdeg", "Ángulo máximo de inclinación (Roll/Pitch) en centésimas de grado"),
    "ATC_ANGLE_MAX": ("Actitud / Control", "deg", "Límite máximo de inclinación permitido por el controlador"),
    "ATC_ANG_RLL_P": ("PID Actitud", "gain", "Ganancia P del lazo de ángulo de alabeo (Roll)"),
    "ATC_ANG_PIT_P": ("PID Actitud", "gain", "Ganancia P del lazo de ángulo de cabeceo (Pitch)"),
    "ATC_ANG_YAW_P": ("PID Actitud", "gain", "Ganancia P del lazo de ángulo de guiñada (Yaw)"),
    "ATC_RAT_RLL_P": ("PID Velocidad Angular", "gain", "Ganancia P de velocidad angular de Roll"),
    "ATC_RAT_PIT_P": ("PID Velocidad Angular", "gain", "Ganancia P de velocidad angular de Pitch"),
    "ATC_RAT_YAW_P": ("PID Velocidad Angular", "gain", "Ganancia P de velocidad angular de Yaw"),
    "ARMING_CHECK": ("Seguridad / Armado", "bitmask", "Máscara de chequeos PreArm antes de permitir armado"),
    "FENCE_ENABLE": ("Geofence", "bool", "Activa (1) o desactiva (0) los límites virtuales de Geofence"),
    "FENCE_ACTION": ("Geofence", "enum", "Acción al violar Geofence (0=Report, 1=RTL/Land, 4=Brake)"),
    "FENCE_ALT_MAX": ("Geofence", "m", "Altitud máxima permitida dentro del Geofence"),
    "FENCE_ALT_MIN": ("Geofence", "m", "Altitud mínima permitida dentro del Geofence"),
    "FENCE_MARGIN": ("Geofence", "m", "Margen de seguridad en metros antes del límite del Geofence"),
    "BATT_MONITOR": ("Batería", "enum", "Tipo de sensor de monitorización de batería"),
    "BATT_CAPACITY": ("Batería", "mAh", "Capacidad nominal total de la batería"),
    "BATT_LOW_VOLT": ("Batería", "V", "Umbral de voltaje bajo para alerta/failsafe"),
    "BATT_CRT_VOLT": ("Batería", "V", "Umbral de voltaje crítico para aterrizaje inmediato"),
    "FS_THR_ENABLE": ("Failsafe", "enum", "Failsafe de radio por pérdida de señal RC"),
    "FS_GCS_ENABLE": ("Failsafe", "enum", "Failsafe por pérdida de heartbeat de la Estación de Tierra"),
}


def classify_param_group(name: str) -> str:
    if name in PARAM_DESCRIPTIONS:
        return PARAM_DESCRIPTIONS[name][0]
    prefix = name.split("_")[0] if "_" in name else name
    groups = {
        "ATC": "PID / Control Actitud",
        "ACRO": "Modo Acro",
        "AHRS": "AHRS / Estimación",
        "ARMING": "Seguridad / Armado",
        "BATT": "Batería",
        "COMPASS": "Brújula / Magnetómetro",
        "EK3": "Filtro Kalman EKF3",
        "FENCE": "Geofence",
        "FLTMODE": "Modos de Vuelo",
        "FS": "Failsafes",
        "GPS": "GPS / GNSS",
        "INS": "IMU / Inercial",
        "LAND": "Aterrizaje",
        "LOIT": "Modo Loiter",
        "MOT": "Motores / Propulsión",
        "PILOT": "Control Piloto",
        "PSC": "Control Posición",
        "RC": "Canales RC",
        "RTL": "Retorno (RTL)",
        "SERIAL": "Puertos Serie",
        "SERVO": "Servos / Salidas PWM",
        "SIM": "Simulador SITL",
        "SR0": "Telemetría Stream 0",
        "SR1": "Telemetría Stream 1",
        "WP": "Navegación / Waypoints",
        "WPNAV": "Navegación / Waypoints",
    }
    return groups.get(prefix, f"Subsistema {prefix}")


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def offset_latlon(lat: float, lon: float, north_m: float, east_m: float) -> Tuple[float, float]:
    dlat = north_m / 111319.5
    cos_lat = max(0.01, math.cos(math.radians(lat)))
    dlon = east_m / (111319.5 * cos_lat)
    return lat + dlat, lon + dlon


def point_in_polygon(lat: float, lon: float, polygon: List[Dict[str, float]]) -> bool:
    n = len(polygon)
    if n < 3:
        return True
    inside = False
    j = n - 1
    for i in range(n):
        yi, xi = polygon[i]["lat"], polygon[i]["lon"]
        yj, xj = polygon[j]["lat"], polygon[j]["lon"]
        intersect = ((yi > lat) != (yj > lat)) and (
            lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-12) + xi
        )
        if intersect:
            inside = not inside
        j = i
    return inside


class InternalDroneSimulator:
    """Simulador cinemático y de sistemas ArduCopter de alta fidelidad para volar sin SITL."""

    def __init__(self, log_cb, preset_key: str = "eetac"):
        self.log = log_cb
        preset = LOCATION_PRESETS.get(preset_key, LOCATION_PRESETS["eetac"])
        self.home_lat = preset["lat"]
        self.home_lon = preset["lon"]
        self.home_alt_msl = preset["alt_msl"]

        self.lat = self.home_lat
        self.lon = self.home_lon
        self.alt = 0.0
        self.vx = 0.0  # North m/s
        self.vy = 0.0  # East m/s
        self.vz = 0.0  # Down m/s (NED: negativo = subiendo)
        self.pitch = 0.0
        self.roll = 0.0
        self.yaw = preset["heading"]
        self.heading_locked = False

        self.state = "disconnected"
        self.flight_mode = "STABILIZE"
        self.armed = False

        self.nav_speed = 5.0  # m/s
        self.target_alt: Optional[float] = None
        self.target_pos: Optional[Tuple[float, float, float]] = None
        self.target_yaw: Optional[float] = None
        self.pad_direction: str = "Stop"
        self.pad_active: bool = False
        self.manual_vel: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
        self.manual_vel_until: float = 0.0

        # Batería LiPo 4S (16.8V lleno -> 14.0V vacío)
        self.battery_pct = 98.0
        self.voltage = 16.65
        self.current = 0.8
        self.mah_used = 45.0

        # Misión y Geofence
        self.mission: Dict[str, Any] = {"speed": 5.0, "takeOffAlt": 10.0, "waypoints": []}
        self.mission_running = False
        self.current_wp_idx = -1
        self.wp_hold_until = 0.0

        self.scenario: List[Dict[str, Any]] = []
        self.fence_enabled = True
        self.fence_max_alt = 120.0
        self.fence_action = "BRAKE"  # REPORT, BRAKE, RTL
        self.fence_breached = False
        self._last_breach_log = 0.0

        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    def start(self, preset_key: str = "eetac"):
        with self._lock:
            preset = LOCATION_PRESETS.get(preset_key, LOCATION_PRESETS["eetac"])
            if self.state == "disconnected":
                self.home_lat = preset["lat"]
                self.home_lon = preset["lon"]
                self.home_alt_msl = preset["alt_msl"]
                self.lat = self.home_lat
                self.lon = self.home_lon
                self.alt = 0.0
                self.yaw = preset["heading"]
            self.state = "connected"
            self.flight_mode = "GUIDED"
            self.armed = False
            self._running = True

        if not self._thread or not self._thread.is_alive():
            self._thread = threading.Thread(target=self._physics_loop, daemon=True)
            self._thread.start()
        self.log("INFO", f"Conectado a SIMULADOR INTERNO en {preset['name']}")
        self.log("INFO", "EKF3 IMU0 & IMU1 inicializados — Posición GPS 3D Fix (14 sats)")

    def stop(self):
        self._running = False
        with self._lock:
            self.state = "disconnected"
            self.armed = False
            self.vx = self.vy = self.vz = 0.0
            self.pad_active = False
            self.mission_running = False
        self.log("INFO", "Simulador interno desconectado")

    def set_home(self, lat: float, lon: float):
        with self._lock:
            self.home_lat = lat
            self.home_lon = lon
            if not self.armed and self.alt < 0.2:
                self.lat = lat
                self.lon = lon
        self.log("INFO", f"Nuevo punto HOME establecido en ({lat:.6f}, {lon:.6f})")

    def arm(self) -> Tuple[bool, str]:
        with self._lock:
            if self.state == "disconnected":
                return False, "El dron no está conectado"
            if self.armed:
                return True, "Motores ya armados"
            self.armed = True
            self.state = "armed"
            if self.flight_mode in ("LAND", "RTL"):
                self.flight_mode = "GUIDED"
        self.log("ARM", "MOTORES ARMADOS — PreArm checks superados")
        return True, "Motores armados en modo " + self.flight_mode

    def disarm(self, force: bool = False) -> Tuple[bool, str]:
        with self._lock:
            if self.alt > 0.4 and not force:
                return False, "No se puede desarmar en vuelo (usa Aterrizar o desarmado de emergencia)"
            self.armed = False
            self.state = "connected"
            self.vx = self.vy = self.vz = 0.0
            self.pad_active = False
            self.mission_running = False
            self.target_pos = None
            self.target_alt = None
            if force and self.alt > 0.4:
                self.alt = 0.0
        self.log("WARN" if force else "INFO", "MOTORES DESARMADOS")
        return True, "Motores desarmados"

    def set_mode(self, mode: str) -> Tuple[bool, str]:
        mode = mode.upper()
        with self._lock:
            if mode == "AUTO":
                if not self.mission.get("waypoints"):
                    return False, "No hay waypoints cargados para modo AUTO"
                self.flight_mode = mode
                self._start_mission_locked()
                self.log("MODE", f"Modo de vuelo cambiado a {mode}")
                return True, f"Modo {mode} activo"
            self.flight_mode = mode
            if mode == "RTL" and self.armed and self.alt > 0.3:
                self.state = "returning"
                self.pad_active = False
                self.mission_running = False
                self.target_pos = (self.home_lat, self.home_lon, max(self.alt, 12.0))
            elif mode == "LAND" and self.armed:
                self.state = "landing"
                self.pad_active = False
                self.mission_running = False
                self.target_pos = None
                self.target_alt = 0.0
            elif mode in ("LOITER", "POSHOLD", "BRAKE"):
                self.pad_active = False
                self.mission_running = False
                self.target_pos = None
                self.target_alt = self.alt
        self.log("MODE", f"Modo de vuelo cambiado a {mode}")
        return True, f"Modo {mode} activo"

    def takeoff(self, altitude: float) -> Tuple[bool, str]:
        altitude = max(1.0, min(120.0, float(altitude)))
        with self._lock:
            if self.state == "disconnected":
                return False, "Conecta primero con el dron"
            if not self.armed:
                self.armed = True
                self.log("ARM", "Auto-armado previo al despegue en GUIDED")
            self.flight_mode = "GUIDED"
            self.state = "takingOff"
            self.pad_active = False
            self.mission_running = False
            self.target_pos = None
            self.target_alt = altitude
        self.log("CMD", f"Iniciando despegue vertical hasta {altitude:.1f} m")
        return True, f"Despegando a {altitude:.1f} m"

    def land(self) -> Tuple[bool, str]:
        return self.set_mode("LAND")

    def rtl(self) -> Tuple[bool, str]:
        if not self.armed or self.alt < 0.3:
            return False, "El dron ya está en tierra"
        return self.set_mode("RTL")

    def goto(self, lat: float, lon: float, alt: Optional[float] = None) -> Tuple[bool, str]:
        with self._lock:
            if not self.armed or self.alt < 0.4:
                return False, "El dron debe despegar antes de volar a un punto (GoTo)"
            dest_alt = float(alt) if alt is not None and alt > 0 else max(2.0, self.alt)
            self.flight_mode = "GUIDED"
            self.state = "flying"
            self.pad_active = False
            self.mission_running = False
            self.target_pos = (float(lat), float(lon), dest_alt)
            self.target_alt = dest_alt
        dist = haversine_m(self.lat, self.lon, lat, lon)
        self.log("NAV", f"Guided GoTo ({lat:.6f}, {lon:.6f}) a {dest_alt:.1f}m — dist {dist:.1f}m")
        return True, f"Volando al destino ({dist:.0f} m)"

    def go(self, direction: str) -> Tuple[bool, str]:
        with self._lock:
            if not self.armed or self.alt < 0.3:
                return False, "Despega primero para usar navegación por vectores"
            self.flight_mode = "GUIDED"
            self.state = "flying"
            self.mission_running = False
            self.target_pos = None
            if direction == "Stop":
                self.pad_active = False
                self.pad_direction = "Stop"
                self.target_alt = self.alt
            else:
                self.pad_active = True
                self.pad_direction = direction
        self.log("NAV", f"Vector navegación: {direction} ({self.nav_speed:.1f} m/s)")
        return True, f"Navegando: {direction}"

    def change_altitude(self, alt: float) -> Tuple[bool, str]:
        alt = max(1.0, min(120.0, float(alt)))
        with self._lock:
            if not self.armed or self.alt < 0.3:
                return False, "El dron no está en el aire"
            self.target_alt = alt
            if self.target_pos:
                self.target_pos = (self.target_pos[0], self.target_pos[1], alt)
        self.log("CMD", f"Nueva altitud objetivo: {alt:.1f} m")
        return True, f"Cambiando altitud a {alt:.1f} m"

    def change_heading(self, deg: float, relative: bool = False, cw: int = 1) -> Tuple[bool, str]:
        with self._lock:
            if relative:
                self.target_yaw = (self.yaw + cw * float(deg)) % 360.0
            else:
                self.target_yaw = float(deg) % 360.0
        self.log("CMD", f"Orientando rumbo (Yaw) a {self.target_yaw:.0f}°")
        return True, f"Rumbo objetivo {self.target_yaw:.0f}°"

    def start_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if not self.mission.get("waypoints"):
                return False, "La misión no tiene waypoints definidos"
            self._start_mission_locked()
        return True, "Ejecutando plan de misión automática"

    def _start_mission_locked(self):
        self.armed = True
        self.flight_mode = "AUTO"
        self.pad_active = False
        self.mission_running = True
        self.current_wp_idx = -1
        tk_alt = float(self.mission.get("takeOffAlt") or 10.0)
        if self.mission.get("speed"):
            self.nav_speed = max(1.0, min(25.0, float(self.mission["speed"])))
        if self.alt < tk_alt - 0.8:
            self.state = "takingOff"
            self.target_alt = tk_alt
            self.target_pos = None
            self.log("MISSION", f"Misión AUTO iniciada: Despegando a {tk_alt:.1f}m ({len(self.mission['waypoints'])} WPs)")
        else:
            self.state = "flying"
            self._advance_mission_wp_locked()

    def _advance_mission_wp_locked(self):
        wps = self.mission.get("waypoints", [])
        self.current_wp_idx += 1
        if self.current_wp_idx >= len(wps):
            self.mission_running = False
            self.current_wp_idx = -1
            self.flight_mode = "RTL"
            self.state = "returning"
            self.target_pos = (self.home_lat, self.home_lon, max(self.alt, 10.0))
            self.log("MISSION", "Todos los waypoints completados — Ejecutando RTL final")
            return

        wp = wps[self.current_wp_idx]
        cmd = wp.get("cmd", "WAYPOINT")
        if "rotAbs" in wp or cmd == "CONDITION_YAW":
            deg = float(wp.get("rotAbs", wp.get("param1", 0.0)))
            self.target_yaw = deg % 360.0
            self.wp_hold_until = time.time() + 2.0
            self.target_pos = None
            self.log("MISSION", f"WP #{self.current_wp_idx + 1}: Giro Yaw a {self.target_yaw:.0f}°")
        elif "rotRel" in wp:
            angle = float(wp.get("rotRel", 0.0))
            direction = int(wp.get("dir", 1))
            self.target_yaw = (self.yaw + direction * angle) % 360.0
            self.wp_hold_until = time.time() + 2.0
            self.target_pos = None
            self.log("MISSION", f"WP #{self.current_wp_idx + 1}: Giro relativo {angle:.0f}°")
        elif cmd == "RTL":
            self.log("MISSION", f"WP #{self.current_wp_idx + 1}: Comando RTL")
            self.mission_running = False
            self.current_wp_idx = -1
            self.flight_mode = "RTL"
            self.state = "returning"
            self.target_pos = (self.home_lat, self.home_lon, max(self.alt, 10.0))
        elif cmd == "LAND":
            self.mission_running = False
            self.current_wp_idx = -1
            self.flight_mode = "LAND"
            self.state = "landing"
            self.target_pos = None
            self.target_alt = 0.0
            self.log("MISSION", "Comando LAND en misión")
        else:
            lat = float(wp["lat"])
            lon = float(wp["lon"])
            alt = float(wp.get("alt", self.mission.get("takeOffAlt", 10.0)))
            hold_s = float(wp.get("delay", 0.0))
            self.target_pos = (lat, lon, alt)
            self.target_alt = alt
            self.wp_hold_until = hold_s  # se aplicará al llegar
            self.log("MISSION", f"Navegando a WP #{self.current_wp_idx + 1}/{len(wps)} ({alt:.0f}m)")

    def _check_geofence(self, lat: float, lon: float, alt: float) -> Optional[str]:
        if not self.fence_enabled or not self.scenario:
            return None
        if alt > self.fence_max_alt:
            return f"Altitud máxima Geofence excedida ({alt:.1f}m > {self.fence_max_alt:.0f}m)"

        inclusion = self.scenario[0]
        if inclusion.get("type") == "polygon" and inclusion.get("waypoints"):
            if not point_in_polygon(lat, lon, inclusion["waypoints"]):
                return "Salida del polígono de inclusión Geofence"
        elif inclusion.get("type") == "circle":
            d = haversine_m(lat, lon, float(inclusion["lat"]), float(inclusion["lon"]))
            if d > float(inclusion.get("radius", 100.0)):
                return "Salida del círculo de inclusión Geofence"

        for idx, obstacle in enumerate(self.scenario[1:], start=1):
            if obstacle.get("type") == "polygon" and obstacle.get("waypoints"):
                if point_in_polygon(lat, lon, obstacle["waypoints"]):
                    return f"Intrusión en zona de exclusión #{idx} (polígono)"
            elif obstacle.get("type") == "circle":
                d = haversine_m(lat, lon, float(obstacle["lat"]), float(obstacle["lon"]))
                if d < float(obstacle.get("radius", 5.0)):
                    return f"Intrusión en obstáculo circular #{idx}"
        return None

    def _physics_loop(self):
        dt = 0.05  # 20 Hz
        last_t = time.time()
        while self._running:
            now = time.time()
            dt = min(0.15, max(0.01, now - last_t))
            last_t = now

            with self._lock:
                if not self.armed:
                    self.vx *= 0.7
                    self.vy *= 0.7
                    self.vz = 0.0
                    self.pitch *= 0.8
                    self.roll *= 0.8
                    self.current = 0.65
                else:
                    des_vn, des_ve, des_vd = 0.0, 0.0, 0.0
                    spd = max(0.5, self.nav_speed)

                    # 1. Control vertical / Despegue / Aterrizaje
                    if self.state == "takingOff" and self.target_alt is not None:
                        err_alt = self.target_alt - self.alt
                        if abs(err_alt) < 0.25:
                            self.alt = self.target_alt
                            self.state = "flying"
                            if self.mission_running and self.current_wp_idx == -1:
                                self._advance_mission_wp_locked()
                            else:
                                self.log("INFO", f"Altitud de despegue alcanzada ({self.alt:.1f} m)")
                        else:
                            des_vd = -max(-3.5, min(3.5, err_alt * 1.4))

                    elif self.state == "landing" or self.flight_mode == "LAND":
                        if self.alt <= 0.12:
                            self.alt = 0.0
                            self.armed = False
                            self.state = "connected"
                            self.flight_mode = "STABILIZE"
                            self.vx = self.vy = self.vz = 0.0
                            self.log("INFO", "Aterrizaje completado — Motores desarmados en tierra")
                        else:
                            land_rate = 0.8 if self.alt < 2.5 else 2.2
                            des_vd = land_rate

                    # 2. Control continuo por teclado (WASD/QE/Espacio/Shift) con dead-man timeout
                    elif self.manual_vel_until > now and self.flight_mode == "GUIDED" and self.state == "flying":
                        mv_fwd, mv_right, mv_down, mv_yaw_dps = self.manual_vel
                        yaw_rad = math.radians(self.yaw)
                        des_vn = mv_fwd * math.cos(yaw_rad) - mv_right * math.sin(yaw_rad)
                        des_ve = mv_fwd * math.sin(yaw_rad) + mv_right * math.cos(yaw_rad)
                        des_vd = mv_down
                        if abs(mv_down) > 0.01:
                            self.target_alt = None
                        elif self.target_alt is None:
                            self.target_alt = self.alt
                        if abs(mv_yaw_dps) > 0.1:
                            self.yaw = (self.yaw + mv_yaw_dps * dt) % 360.0
                            self.target_yaw = None

                    # 2b. Navegación por Pad 3x3
                    elif self.pad_active:
                        d = self.pad_direction
                        diag = spd * 0.7071
                        yaw_rad = math.radians(self.yaw)
                        if d == "North":
                            des_vn, des_ve = spd, 0.0
                        elif d == "South":
                            des_vn, des_ve = -spd, 0.0
                        elif d == "East":
                            des_vn, des_ve = 0.0, spd
                        elif d == "West":
                            des_vn, des_ve = 0.0, -spd
                        elif d == "NorthEast":
                            des_vn, des_ve = diag, diag
                        elif d == "NorthWest":
                            des_vn, des_ve = diag, -diag
                        elif d == "SouthEast":
                            des_vn, des_ve = -diag, diag
                        elif d == "SouthWest":
                            des_vn, des_ve = -diag, -diag
                        elif d == "Forward":
                            des_vn, des_ve = math.cos(yaw_rad) * spd, math.sin(yaw_rad) * spd
                        elif d == "Back":
                            des_vn, des_ve = -math.cos(yaw_rad) * spd, -math.sin(yaw_rad) * spd
                        elif d == "Right":
                            des_vn, des_ve = -math.sin(yaw_rad) * spd, math.cos(yaw_rad) * spd
                        elif d == "Left":
                            des_vn, des_ve = math.sin(yaw_rad) * spd, -math.cos(yaw_rad) * spd
                        elif d == "Up":
                            des_vd = -min(3.0, spd * 0.6)
                            self.target_alt = None
                        elif d == "Down":
                            des_vd = min(2.5, spd * 0.5)
                            self.target_alt = None

                        if not self.heading_locked and d in (
                            "North", "South", "East", "West",
                            "NorthEast", "NorthWest", "SouthEast", "SouthWest",
                        ) and (abs(des_vn) > 0.1 or abs(des_ve) > 0.1):
                            self.target_yaw = (math.degrees(math.atan2(des_ve, des_vn)) + 360.0) % 360.0

                    # 3. Navegación hacia Waypoint / GoTo / RTL
                    elif self.target_pos is not None:
                        t_lat, t_lon, t_alt = self.target_pos
                        dist_2d = haversine_m(self.lat, self.lon, t_lat, t_lon)
                        brg = bearing_deg(self.lat, self.lon, t_lat, t_lon)
                        err_alt = t_alt - self.alt
                        des_vd = -max(-3.0, min(2.5, err_alt * 1.1))

                        if dist_2d > 0.6:
                            cruise = min(spd, max(0.8, dist_2d * 0.85))
                            brg_rad = math.radians(brg)
                            des_vn = math.cos(brg_rad) * cruise
                            des_ve = math.sin(brg_rad) * cruise
                            if not self.heading_locked and dist_2d > 1.5:
                                self.target_yaw = brg
                        elif abs(err_alt) < 0.5:
                            # Hemos llegado al punto objetivo
                            if self.flight_mode == "RTL" or self.state == "returning":
                                self.target_pos = None
                                self.state = "landing"
                                self.flight_mode = "LAND"
                                self.log("INFO", "Posición HOME alcanzada — Descendiendo para aterrizar")
                            elif self.mission_running:
                                if self.wp_hold_until > 0 and self.wp_hold_until < 1000:
                                    # delay relativo configurado en el WP
                                    self.wp_hold_until = now + self.wp_hold_until
                                    self.target_pos = None
                                else:
                                    self._advance_mission_wp_locked()
                            else:
                                self.target_pos = None
                                self.target_alt = t_alt
                                self.log("NAV", "Destino Guided alcanzado — Manteniendo posición")

                    # Espera en waypoint (Loiter / Yaw condition)
                    elif self.mission_running and now >= self.wp_hold_until:
                        self._advance_mission_wp_locked()

                    # Mantenimiento de altitud cuando no hay comando vertical explícito
                    if des_vd == 0.0 and self.target_alt is not None and self.state == "flying":
                        err_alt = self.target_alt - self.alt
                        des_vd = -max(-2.5, min(2.5, err_alt * 1.2))

                    # Suavizado inercial de velocidades
                    alpha = min(1.0, dt * 3.8)
                    self.vx += (des_vn - self.vx) * alpha
                    self.vy += (des_ve - self.vy) * alpha
                    self.vz += (des_vd - self.vz) * alpha

                    # Integración de posición con chequeo Geofence
                    next_lat, next_lon = offset_latlon(self.lat, self.lon, self.vx * dt, self.vy * dt)
                    next_alt = max(0.0, self.alt - self.vz * dt)

                    breach_reason = self._check_geofence(next_lat, next_lon, next_alt)
                    if breach_reason:
                        self.fence_breached = True
                        if now - self._last_breach_log > 3.0:
                            self._last_breach_log = now
                            self.log("WARN", f"ALERTA GEOFENCE: {breach_reason} -> Acción {self.fence_action}")
                        if self.fence_action == "RTL" and self.flight_mode != "RTL":
                            self.flight_mode = "RTL"
                            self.state = "returning"
                            self.pad_active = False
                            self.mission_running = False
                            self.target_pos = (self.home_lat, self.home_lon, max(self.alt, 10.0))
                        elif self.fence_action == "BRAKE":
                            # Solo bloquea si está intentando cruzar desde dentro hacia fuera
                            if not self._check_geofence(self.lat, self.lon, self.alt):
                                self.vx = 0.0
                                self.vy = 0.0
                                self.pad_active = False
                                self.target_pos = None
                                next_lat, next_lon = self.lat, self.lon
                                next_alt = min(next_alt, self.fence_max_alt)
                    else:
                        self.fence_breached = False

                    self.lat, self.lon, self.alt = next_lat, next_lon, next_alt
                    if self.alt <= 0.05 and des_vd > 0 and self.state == "flying":
                        self.alt = 0.05

                    # Giro suave de guiñada (Yaw)
                    if self.target_yaw is not None:
                        diff = ((self.target_yaw - self.yaw + 540.0) % 360.0) - 180.0
                        max_step = 65.0 * dt
                        if abs(diff) <= max_step:
                            self.yaw = self.target_yaw % 360.0
                            self.target_yaw = None
                        else:
                            self.yaw = (self.yaw + math.copysign(max_step, diff)) % 360.0

                    # Cálculo físico de Pitch y Roll en el marco del cuerpo (Body Frame)
                    yaw_rad = math.radians(self.yaw)
                    v_fwd = self.vx * math.cos(yaw_rad) + self.vy * math.sin(yaw_rad)
                    v_right = -self.vx * math.sin(yaw_rad) + self.vy * math.cos(yaw_rad)
                    target_pitch = max(-24.0, min(24.0, -v_fwd * 2.4))
                    target_roll = max(-26.0, min(26.0, v_right * 2.5))
                    self.pitch += (target_pitch - self.pitch) * min(1.0, dt * 6.0)
                    self.roll += (target_roll - self.roll) * min(1.0, dt * 6.0)

                    # Consumo realista de batería 4S
                    horiz_spd = math.hypot(self.vx, self.vy)
                    climb = max(0.0, -self.vz)
                    self.current = 11.5 + horiz_spd * 1.15 + climb * 3.2
                    self.mah_used += (self.current * 1000.0) * (dt / 3600.0)
                    self.battery_pct = max(0.0, 98.0 - (self.mah_used / 5200.0) * 100.0)
                    open_circuit_v = 14.0 + (self.battery_pct / 100.0) * 2.8
                    self.voltage = max(13.2, open_circuit_v - self.current * 0.022)

            time.sleep(0.05)


class DroneManager:
    """Gestor unificado de Estación de Tierra: soporta dronLink (MAVLink/SITL/Serie) y Simulador Interno."""

    def __init__(self):
        self._lock = threading.RLock()
        self.logs: deque = deque(maxlen=250)
        self.sim = InternalDroneSimulator(self._add_log)
        self.hub = MavlinkTcpHub(host="127.0.0.1", port=5765, log_cb=self._add_log)
        self.dron: Optional[Any] = None
        self.backend_mode: str = "disconnected"  # "disconnected" | "sim" | "mavlink"
        self.connection_string: str = ""
        self.baud: int = 115200
        self.connected_since: Optional[float] = None
        self._last_mission: Dict[str, Any] = {"speed": 5.0, "takeOffAlt": 10.0, "waypoints": []}

        # Estado extra capturado de mensajes MAVLink crudos cuando usamos dronLink
        self._mav_extra: Dict[str, Any] = {}
        self._reset_mav_extra()

        # Banco local de parámetros inicializado desde parametrillos.param
        self.params_db: Dict[str, float] = {}
        self._load_default_param_file()
        self._add_log("SYSTEM", "Estación de Tierra SASP lista — Selecciona enlace y pulsa CONECTAR")

    @staticmethod
    def _empty_gps_slot() -> Dict[str, Any]:
        return {
            "sats": 0,
            "fix_type": 0,
            "hdop": 99.9,
            "lat": 0.0,
            "lon": 0.0,
            "alt_msl": 0.0,
            "ground_speed": 0.0,
            "cog": 0.0,
            "packets": 0,
            "fix_logged": False,
        }

    def _reset_mav_extra(self):
        self._mav_extra = {
            "pitch": 0.0,
            "roll": 0.0,
            "yaw": 0.0,
            "climb": 0.0,
            "airspeed": 0.0,
            "throttle": 0,
            "gps1": self._empty_gps_slot(),
            "gps2": self._empty_gps_slot(),
            "home_lat": None,
            "home_lon": None,
            "current_wp": -1,
            "fence_breached": False,
            "armed": None,
            "last_heartbeat": None,
        }

    def _select_best_gps(self) -> Dict[str, Any]:
        g1 = self._mav_extra.get("gps1") or self._empty_gps_slot()
        g2 = self._mav_extra.get("gps2") or self._empty_gps_slot()
        score1 = (g1["fix_type"], g1["sats"], 1 if g1["packets"] > 0 else 0)
        score2 = (g2["fix_type"], g2["sats"], 1 if g2["packets"] > 0 else 0)
        return g2 if score2 > score1 else g1

    def _add_log(self, level: str, text: str):
        entry = {
            "ts": datetime.now().strftime("%H:%M:%S"),
            "level": level,
            "text": text,
        }
        self.logs.append(entry)

    def _load_default_param_file(self):
        param_path = BASE_DIR / "data" / "parametrillos.param"
        if not param_path.exists():
            param_path = SASP_DIR / "parametrillos.param"
        if param_path.exists():
            try:
                content = param_path.read_text(encoding="utf-8", errors="ignore")
                count = self.import_param_text(content, log_event=False)
                self._add_log("PARAM", f"Cargados {count} parámetros base desde {param_path.name}")
            except Exception as exc:
                self._add_log("WARN", f"No se pudo leer {param_path.name}: {exc}")

    def list_available_links(self) -> List[Dict[str, Any]]:
        com_ports: List[Dict[str, Any]] = []

        def _com_sort_key(item: Dict[str, Any]) -> Tuple[int, str]:
            m = re.search(r"(\d+)$", item["value"])
            return (int(m.group(1)) if m else 9999, item["value"])

        if SERIAL_PORTS_AVAILABLE:
            try:
                for port in serial.tools.list_ports.comports():
                    desc = port.description or "Puerto serie"
                    label = desc if port.device in desc else f"{port.device} — {desc}"
                    com_ports.append({
                        "group": "Puertos COM",
                        "value": port.device,
                        "label": label,
                    })
            except Exception:
                pass

        if not com_ports and winreg is not None:
            try:
                with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
                    idx = 0
                    while True:
                        try:
                            dev_name, com_dev, _ = winreg.EnumValue(key, idx)
                            com_ports.append({
                                "group": "Puertos COM",
                                "value": str(com_dev),
                                "label": f"{com_dev} — {dev_name}",
                            })
                            idx += 1
                        except OSError:
                            break
            except Exception:
                pass

        com_ports.sort(key=_com_sort_key)

        network_links = [
            {"group": "TCP / UDP MAVLink", "value": "tcp:127.0.0.1:5763", "label": "TCP SITL DronLink (127.0.0.1:5763)"},
            {"group": "TCP / UDP MAVLink", "value": "tcp:127.0.0.1:5762", "label": "TCP SITL Mission Planner (127.0.0.1:5762)"},
            {"group": "TCP / UDP MAVLink", "value": "tcp:127.0.0.1:5760", "label": "TCP SITL Primario (127.0.0.1:5760)"},
            {"group": "TCP / UDP MAVLink", "value": "udp:127.0.0.1:14550", "label": "UDP MAVLink (127.0.0.1:14550)"},
        ]
        sim_links = [
            {"group": "Simulador Interno", "value": "sim:eetac", "label": "SIMULADOR INTERNO — DroneLab EETAC"},
            {"group": "Simulador Interno", "value": "sim:campnou", "label": "SIMULADOR INTERNO — Campus Nord BCN"},
        ]
        return com_ports + network_links + sim_links

    def list_saved_scenarios(self) -> List[Dict[str, Any]]:
        scenarios_dir = BASE_DIR / "data" / "scenarios"
        if not scenarios_dir.exists():
            scenarios_dir = MP1_DIR / "demostradores" / "scenarios"
        items = []
        if scenarios_dir.exists():
            for path in sorted(scenarios_dir.glob("*.json")):
                try:
                    data = json.loads(path.read_text(encoding="utf-8"))
                    if isinstance(data, list) and data:
                        items.append({
                            "name": path.stem,
                            "filename": path.name,
                            "zones": len(data),
                            "scenario": data,
                        })
                except Exception:
                    continue
        return items

    def connect(self, connection_string: str, baud: int = 115200) -> Tuple[bool, str]:
        connection_string = (connection_string or "sim:eetac").strip()
        if self.backend_mode != "disconnected":
            self.disconnect()
        self._reset_mav_extra()

        # 1. Modo Simulador Interno
        if connection_string.lower().startswith("sim"):
            preset_key = "campnou" if "campnou" in connection_string.lower() else "eetac"
            self.sim.start(preset_key=preset_key)
            self.backend_mode = "sim"
            self.connection_string = connection_string
            self.baud = baud
            self.connected_since = time.time()
            return True, f"Conectado a Simulador Interno ({preset_key.upper()})"

        # 2. Modo Real MAVLink / dronLink
        if not DRONLINK_AVAILABLE:
            return False, "La librería dronLink / pymavlink no está disponible en este entorno"

        # Pre-chequeo rápido de socket TCP para no colgar wait_heartbeat() si SITL está cerrado
        if connection_string.lower().startswith("tcp:"):
            parts = connection_string.split(":")
            if len(parts) == 3:
                host, port_str = parts[1], parts[2]
                try:
                    with socket.create_connection((host, int(port_str)), timeout=2.5):
                        pass
                except (ValueError, OSError):
                    msg = (
                        f"No hay respuesta en {connection_string}. "
                        "Asegúrate de tener abierto el simulador SITL o elige 'SIMULADOR INTERNO' arriba a la derecha."
                    )
                    self._add_log("ERROR", msg)
                    return False, msg

        dron = None
        try:
            self._add_log("INFO", f"Abriendo enlace MAVLink en {connection_string} @ {baud}...")
            dron = Dron(verbose=False)
            dron.connect(connection_string, int(baud), freq=10, blocking=True)
            with self._lock:
                self.dron = dron
                self.backend_mode = "mavlink"
                self.connection_string = connection_string
                self.baud = int(baud)
                self.connected_since = time.time()
                self._reset_mav_extra()
                self._mav_extra["last_heartbeat"] = time.time()

                # Sincronizar parámetros leídos por dronLink
                if getattr(dron, "parametros", None):
                    for k, info in dron.parametros.items():
                        if isinstance(info, dict) and "value" in info:
                            self.params_db[k] = float(info["value"])

            # Registrar handlers MAVLink adicionales para Horizonte Artificial (ATTITUDE), VFR_HUD, GPS y STATUSTEXT
            self._register_mavlink_handlers(dron)
            self._add_log("INFO", f"Enlace MAVLink establecido con éxito ({len(self.params_db)} parámetros sincronizados)")
            return True, f"Conectado a {connection_string}"
        except Exception as exc:
            if dron is not None:
                try:
                    if getattr(dron, "message_handler", None):
                        dron.message_handler.stop()
                    if getattr(dron, "vehicle", None):
                        dron.vehicle.close()
                except Exception:
                    pass
            with self._lock:
                self.dron = None
                self.backend_mode = "disconnected"
            err_msg = f"Error al conectar con {connection_string}: {exc}"
            self._add_log("ERROR", err_msg)
            return False, err_msg

    def _register_mavlink_handlers(self, dron: Any):
        mh = getattr(dron, "message_handler", None)
        if not mh:
            return

        def on_attitude(msg):
            self._mav_extra["roll"] = math.degrees(msg.roll)
            self._mav_extra["pitch"] = math.degrees(msg.pitch)
            self._mav_extra["yaw"] = (math.degrees(msg.yaw) + 360.0) % 360.0

        def on_vfr(msg):
            self._mav_extra["climb"] = float(msg.climb)
            self._mav_extra["airspeed"] = float(msg.airspeed)
            self._mav_extra["throttle"] = int(msg.throttle)

        def _apply_raw_gps(msg, slot_key: str, source_label: str):
            slot = self._mav_extra[slot_key]
            sats = int(getattr(msg, "satellites_visible", 0) or 0)
            if sats == 255:
                sats = 0
            fix_type = int(getattr(msg, "fix_type", 0) or 0)
            eph = getattr(msg, "eph", 65535)
            hdop = round(eph / 100.0, 2) if (eph and 0 < eph < 65535) else 99.9
            g_lat = float(getattr(msg, "lat", 0) or 0) / 1e7
            g_lon = float(getattr(msg, "lon", 0) or 0) / 1e7
            g_alt = float(getattr(msg, "alt", 0) or 0) / 1000.0
            vel = getattr(msg, "vel", 65535)
            cog = getattr(msg, "cog", 65535)

            slot["sats"] = sats
            slot["fix_type"] = fix_type
            slot["hdop"] = hdop
            if abs(g_lat) > 0.001 or abs(g_lon) > 0.001:
                slot["lat"] = g_lat
                slot["lon"] = g_lon
            if g_alt != 0.0:
                slot["alt_msl"] = g_alt
            if vel != 65535:
                slot["ground_speed"] = float(vel) / 100.0
            if cog != 65535:
                slot["cog"] = float(cog) / 100.0

            slot["packets"] += 1
            if slot["packets"] == 1:
                self._add_log("INFO", f"Telemetría {source_label} recibida ({sats} sats, fix={fix_type})")
            if fix_type >= 3 and not slot["fix_logged"]:
                slot["fix_logged"] = True
                self._add_log("INFO", f"{source_label} 3D Fix adquirido ({sats} sats, HDOP {hdop})")

        def on_gps(msg):
            _apply_raw_gps(msg, "gps1", "GPS1")

        def on_gps2(msg):
            _apply_raw_gps(msg, "gps2", "GPS2")

        def on_statustext(msg):
            txt = getattr(msg, "text", "")
            if isinstance(txt, bytes):
                txt = txt.decode("utf-8", errors="ignore")
            txt = txt.strip("\x00").strip()
            if txt:
                sev = getattr(msg, "severity", 6)
                lvl = "ERROR" if sev <= 3 else ("WARN" if sev == 4 else "MAV")
                self._add_log(lvl, txt)

        def on_mission_current(msg):
            self._mav_extra["current_wp"] = int(getattr(msg, "seq", 0))

        def on_fence_status(msg):
            with self._lock:
                self._mav_extra["fence_breached"] = bool(getattr(msg, "breach_status", 0))

        def on_heartbeat(msg):
            # Ignorar heartbeats de otras GCS (p. ej. Mission Planner) o componentes ajenos al autopiloto
            msg_type = getattr(msg, "type", None)
            autopilot = getattr(msg, "autopilot", None)
            if msg_type == getattr(mavutil.mavlink, "MAV_TYPE_GCS", 6) or autopilot == getattr(mavutil.mavlink, "MAV_AUTOPILOT_INVALID", 8):
                return
            get_sys = getattr(msg, "get_srcSystem", None)
            target_sys = getattr(getattr(dron, "vehicle", None), "target_system", 0)
            if callable(get_sys) and target_sys and get_sys() != target_sys:
                return
            get_comp = getattr(msg, "get_srcComponent", None)
            target_comp = getattr(getattr(dron, "vehicle", None), "target_component", 0)
            if callable(get_comp) and target_comp and get_comp() != target_comp:
                return

            base_mode = int(getattr(msg, "base_mode", 0) or 0)
            armed_flag = bool(base_mode & getattr(mavutil.mavlink, "MAV_MODE_FLAG_SAFETY_ARMED", 128))
            with self._lock:
                self._mav_extra["armed"] = armed_flag
                self._mav_extra["last_heartbeat"] = time.time()
                # Sincronizar dron.state cuando se arma/despega desde otra GCS (ej. Mission Planner) o RC
                if armed_flag:
                    if float(dron.alt or 0.0) > 0.5 and dron.state in ("connected", "armed"):
                        dron.state = "flying"
                    elif dron.state == "connected":
                        dron.state = "armed"
                elif dron.state in ("armed", "flying", "landing", "returning", "takingOff"):
                    dron.state = "connected"

        mh.register_handler("HEARTBEAT", on_heartbeat)
        mh.register_handler("ATTITUDE", on_attitude)
        mh.register_handler("VFR_HUD", on_vfr)
        mh.register_handler("GPS_RAW_INT", on_gps)
        mh.register_handler("GPS2_RAW", on_gps2)
        mh.register_handler("STATUSTEXT", on_statustext)
        mh.register_handler("MISSION_CURRENT", on_mission_current)
        mh.register_handler("FENCE_STATUS", on_fence_status)

        # Activar Hub MAVLink TCP (127.0.0.1:5765) para compartir el puerto COM con Mission Planner oficial
        if self.hub.start(dron.vehicle) and hasattr(mh, "set_raw_listener"):
            mh.set_raw_listener(self.hub.broadcast_message)

        # Solicitar explícitamente intervalos de GPS, posición global, actitud y batería (ArduPilot 4.x+)
        intervals = [
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_GPS_RAW_INT", 24), 200000),         # 5 Hz
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_GPS2_RAW", 124), 500000),           # 2 Hz
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_GLOBAL_POSITION_INT", 33), 100000), # 10 Hz
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_ATTITUDE", 30), 66666),             # 15 Hz
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_VFR_HUD", 74), 200000),             # 5 Hz
            (getattr(mavutil.mavlink, "MAVLINK_MSG_ID_SYS_STATUS", 1), 500000),           # 2 Hz
        ]
        for msg_id, interval_us in intervals:
            try:
                dron.vehicle.mav.command_long_send(
                    dron.vehicle.target_system,
                    dron.vehicle.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    interval_us,
                    0, 0, 0, 0, 0,
                )
            except Exception:
                pass

        # Compatibilidad con streams legacy MAVLink
        for stream_id, rate_hz in (
            (getattr(mavutil.mavlink, "MAV_DATA_STREAM_EXTENDED_STATUS", 2), 2),
            (getattr(mavutil.mavlink, "MAV_DATA_STREAM_POSITION", 6), 5),
        ):
            try:
                dron.vehicle.mav.request_data_stream_send(
                    dron.vehicle.target_system,
                    dron.vehicle.target_component,
                    stream_id,
                    rate_hz,
                    1,
                )
            except Exception:
                pass

    def disconnect(self) -> Tuple[bool, str]:
        self.hub.stop()
        with self._lock:
            mode = self.backend_mode
            dron = self.dron
            self.dron = None
            self.backend_mode = "disconnected"
            self.connection_string = ""
            self.connected_since = None

        if mode == "sim":
            self.sim.stop()
        elif mode == "mavlink" and dron is not None:
            try:
                dron.state = "connected"
                dron.disconnect()
            except Exception:
                try:
                    if getattr(dron, "message_handler", None):
                        dron.message_handler.stop()
                    if getattr(dron, "vehicle", None):
                        dron.vehicle.close()
                except Exception:
                    pass
            self._add_log("INFO", "Enlace MAVLink cerrado")

        return True, "Desconectado"

    def get_telemetry_snapshot(self) -> Dict[str, Any]:
        uptime = int(time.time() - self.connected_since) if self.connected_since else 0

        if self.backend_mode == "sim":
            s = self.sim
            with s._lock:
                dist_home = haversine_m(s.lat, s.lon, s.home_lat, s.home_lon)
                gs = math.hypot(s.vx, s.vy)
                climb = -s.vz
                throttle = 0
                if s.armed:
                    throttle = int(max(12, min(95, 48 + climb * 10 + gs * 2.2)))
                snap = {
                    "connected": True,
                    "backend": "sim",
                    "link": self.connection_string,
                    "uptime": uptime,
                    "state": s.state,
                    "armed": s.armed,
                    "flightMode": s.flight_mode,
                    "lat": round(s.lat, 7),
                    "lon": round(s.lon, 7),
                    "alt": round(s.alt, 2),
                    "altMsl": round(s.home_alt_msl + s.alt, 2),
                    "homeLat": round(s.home_lat, 7),
                    "homeLon": round(s.home_lon, 7),
                    "distToHome": round(dist_home, 1),
                    "groundSpeed": round(gs, 2),
                    "airSpeed": round(gs * 1.03, 2),
                    "climbRate": round(climb, 2),
                    "heading": round(s.yaw % 360.0, 1),
                    "pitch": round(s.pitch, 2),
                    "roll": round(s.roll, 2),
                    "throttle": throttle,
                    "voltage": round(s.voltage, 2),
                    "current": round(s.current, 2),
                    "batteryPct": round(s.battery_pct, 0),
                    "mahUsed": round(s.mah_used, 0),
                    "gpsSats": 14,
                    "gpsFix": "3D DGPS",
                    "hdop": 0.68,
                    "ekfOk": True,
                    "headingLocked": s.heading_locked,
                    "navSpeed": round(s.nav_speed, 1),
                    "currentWp": s.current_wp_idx + 1 if s.mission_running and s.current_wp_idx >= 0 else 0,
                    "missionRunning": s.mission_running,
                    "fenceBreached": s.fence_breached,
                }
            with self._lock:
                snap["logs"] = list(self.logs)[-40:]
            return snap

        with self._lock:
            mode = self.backend_mode
            d = self.dron
            mav_extra = dict(self._mav_extra)
            logs_copy = list(self.logs)[-40:]

        if mode == "mavlink" and d is not None:
            best_gps = self._select_best_gps()
            lat = float(d.lat or 0.0)
            lon = float(d.lon or 0.0)
            if abs(lat) <= 0.001 and abs(lon) <= 0.001:
                lat = float(best_gps["lat"] or 0.0)
                lon = float(best_gps["lon"] or 0.0)
            if (abs(lat) > 0.001 or abs(lon) > 0.001) and mav_extra["home_lat"] is None:
                with self._lock:
                    self._mav_extra["home_lat"] = lat
                    self._mav_extra["home_lon"] = lon
                mav_extra["home_lat"] = lat
                mav_extra["home_lon"] = lon
            h_lat = mav_extra["home_lat"] or lat
            h_lon = mav_extra["home_lon"] or lon
            dist_home = haversine_m(lat, lon, h_lat, h_lon) if ((abs(lat) > 0.001 or abs(lon) > 0.001) and (abs(h_lat) > 0.001 or abs(h_lon) > 0.001)) else 0.0
            armed = bool(mav_extra["armed"]) if mav_extra["armed"] is not None else (d.state in ("armed", "takingOff", "flying", "returning", "landing"))
            last_hb = mav_extra.get("last_heartbeat")
            link_alive = (time.time() - last_hb) < 5.0 if last_hb is not None else True
            fix_map = {0: "No GPS", 1: "Sin Fix", 2: "2D Fix", 3: "3D Fix", 4: "DGPS", 5: "RTK Float", 6: "RTK Fixed"}
            hdg = float(d.heading) if d.heading is not None else mav_extra["yaw"]
            gs = float(d.groundSpeed or 0.0)
            if gs == 0.0 and best_gps["ground_speed"] > 0.0:
                gs = best_gps["ground_speed"]
            alt_rel = float(d.alt or 0.0)
            alt_msl = best_gps["alt_msl"] if best_gps["alt_msl"] != 0.0 else (alt_rel + 12.0)
            return {
                "connected": link_alive,
                "backend": "mavlink",
                "link": self.connection_string,
                "uptime": uptime,
                "state": d.state,
                "armed": armed,
                "flightMode": d.flightMode or "GUIDED",
                "lat": round(lat, 7),
                "lon": round(lon, 7),
                "alt": round(alt_rel, 2),
                "altMsl": round(alt_msl, 2),
                "homeLat": round(h_lat, 7),
                "homeLon": round(h_lon, 7),
                "distToHome": round(dist_home, 1),
                "groundSpeed": round(gs, 2),
                "airSpeed": round(float(mav_extra["airspeed"] or gs), 2),
                "climbRate": round(float(mav_extra["climb"]), 2),
                "heading": round(hdg % 360.0, 1),
                "pitch": round(float(mav_extra["pitch"]), 2),
                "roll": round(float(mav_extra["roll"]), 2),
                "throttle": int(mav_extra["throttle"]),
                "voltage": round(float(d.voltage_battery or 0.0), 2),
                "current": round(float(d.current_battery or 0.0), 2),
                "batteryPct": max(0, int(d.battery_remaining or 0)),
                "mahUsed": 0,
                "gpsSats": best_gps["sats"],
                "gpsFix": fix_map.get(best_gps["fix_type"], "No GPS"),
                "hdop": best_gps["hdop"],
                "ekfOk": True,
                "headingLocked": False,
                "navSpeed": round(float(d.navSpeed or 1.0), 1),
                "currentWp": max(0, mav_extra["current_wp"]),
                "missionRunning": (d.flightMode == "AUTO"),
                "fenceBreached": mav_extra["fence_breached"],
                "hubActive": self.hub.active,
                "hubPort": self.hub.port if self.hub.active else 0,
                "hubClients": self.hub.client_count,
                "logs": logs_copy,
            }

        # Desconectado: mostrar vista previa estática centrada en EETAC
        preset = LOCATION_PRESETS["eetac"]
        return {
            "connected": False,
            "backend": "disconnected",
            "link": "",
            "uptime": 0,
            "state": "disconnected",
            "armed": False,
            "flightMode": "DISCONNECTED",
            "lat": preset["lat"],
            "lon": preset["lon"],
            "alt": 0.0,
            "altMsl": preset["alt_msl"],
            "homeLat": preset["lat"],
            "homeLon": preset["lon"],
            "distToHome": 0.0,
            "groundSpeed": 0.0,
            "airSpeed": 0.0,
            "climbRate": 0.0,
            "heading": preset["heading"],
            "pitch": 0.0,
            "roll": 0.0,
            "throttle": 0,
            "voltage": 0.0,
            "current": 0.0,
            "batteryPct": 0,
            "mahUsed": 0,
            "gpsSats": 0,
            "gpsFix": "Sin Enlace",
            "hdop": 99.9,
            "ekfOk": False,
            "headingLocked": False,
            "navSpeed": 5.0,
            "currentWp": 0,
            "missionRunning": False,
            "fenceBreached": False,
            "logs": list(self.logs)[-40:],
        }

    # ----------------- Comandos de Vuelo -----------------
    def execute_command(self, action: str, payload: Dict[str, Any]) -> Tuple[bool, str]:
        if self.backend_mode == "disconnected":
            return False, "Conecta primero la estación de tierra (arriba a la derecha)"

        if self.backend_mode == "sim":
            return self._exec_sim_command(action, payload)
        return self._exec_mav_command(action, payload)

    def _exec_sim_command(self, action: str, payload: Dict[str, Any]) -> Tuple[bool, str]:
        s = self.sim
        if action == "arm":
            return s.arm()
        if action == "disarm":
            return s.disarm(force=bool(payload.get("force", False)))
        if action == "takeoff":
            return s.takeoff(float(payload.get("alt", 5.0)))
        if action == "land":
            return s.land()
        if action == "rtl":
            return s.rtl()
        if action == "set_mode":
            return s.set_mode(str(payload.get("mode", "GUIDED")))
        if action == "goto":
            return s.goto(
                float(payload["lat"]),
                float(payload["lon"]),
                float(payload["alt"]) if payload.get("alt") is not None else None,
            )
        if action == "go":
            return s.go(str(payload.get("direction", "Stop")))
        if action == "manual_vel":
            with s._lock:
                if not s.armed or s.alt < 0.3:
                    return False, "Despega primero para usar control por teclado"
                if s.flight_mode in ("RTL", "LAND", "AUTO", "BRAKE") or s.state in ("returning", "landing"):
                    return False, f"Control manual bloqueado por seguridad en modo {s.flight_mode}"
                vx_n = max(-1.0, min(1.0, float(payload.get("vx", 0.0))))
                vy_n = max(-1.0, min(1.0, float(payload.get("vy", 0.0))))
                vz_n = max(-1.0, min(1.0, float(payload.get("vz", 0.0))))
                yr_n = max(-1.0, min(1.0, float(payload.get("yaw_rate", 0.0))))
                # Normalizar vector horizontal para no exceder nav_speed en diagonales
                h_mag = math.hypot(vx_n, vy_n)
                if h_mag > 1.0:
                    vx_n /= h_mag
                    vy_n /= h_mag
                spd = max(0.5, s.nav_speed)
                max_up = min(3.0, spd * 0.6)
                max_dn = min(2.5, spd * 0.5)
                mv_fwd = vx_n * spd
                mv_right = vy_n * spd
                mv_down = (vz_n * max_dn) if vz_n > 0 else (vz_n * max_up)
                mv_yaw_dps = yr_n * 45.0

                # Respetar límites de altitud de seguridad / Geofence
                if s.fence_enabled and mv_down < 0 and s.alt >= s.fence_max_alt - 1.0:
                    mv_down = 0.0
                if mv_down > 0 and s.alt <= 0.6:
                    mv_down = 0.0

                s.pad_active = False
                s.target_pos = None
                if abs(mv_fwd) < 0.01 and abs(mv_right) < 0.01 and abs(mv_down) < 0.01 and abs(mv_yaw_dps) < 0.1:
                    s.manual_vel = (0.0, 0.0, 0.0, 0.0)
                    s.manual_vel_until = 0.0
                    s.target_alt = s.alt
                else:
                    s.manual_vel = (mv_fwd, mv_right, mv_down, mv_yaw_dps)
                    s.manual_vel_until = time.time() + 0.6
            return True, "OK"
        if action == "set_speed":
            spd = max(0.5, min(25.0, float(payload.get("speed", 5.0))))
            s.nav_speed = spd
            self.params_db["WPNAV_SPEED"] = spd * 100.0
            self._add_log("CMD", f"Velocidad de navegación ajustada a {spd:.1f} m/s")
            return True, f"Velocidad fijada a {spd:.1f} m/s"
        if action == "change_altitude":
            return s.change_altitude(float(payload.get("alt", 10.0)))
        if action == "change_heading":
            return s.change_heading(
                float(payload.get("heading", 0.0)),
                relative=bool(payload.get("relative", False)),
                cw=int(payload.get("dir", 1)),
            )
        if action == "fix_heading":
            locked = bool(payload.get("locked", True))
            s.heading_locked = locked
            self._add_log("CMD", "Rumbo (Heading) bloqueado" if locked else "Rumbo automático liberado")
            return True, "Heading fijado" if locked else "Heading liberado"
        if action == "set_home":
            s.set_home(float(payload["lat"]), float(payload["lon"]))
            return True, "Posición Home actualizada"
        return False, f"Comando desconocido: {action}"

    def _exec_mav_command(self, action: str, payload: Dict[str, Any]) -> Tuple[bool, str]:
        d = self.dron
        if d is None:
            return False, "Objeto dronLink no inicializado"

        try:
            if action == "arm":
                ok = d.arm(blocking=False, callback=lambda: self._add_log("ARM", "Dron armado en GUIDED"))
                return (True, "Armando motores...") if ok else (False, f"No se puede armar en estado {d.state}")
            if action == "disarm":
                force = 21196 if payload.get("force") else 0
                d.vehicle.mav.command_long_send(
                    d.vehicle.target_system, d.vehicle.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, force, 0, 0, 0, 0, 0,
                )
                self._add_log("INFO", "Orden de desarmado enviada")
                return True, "Orden de desarmado enviada"
            if action == "takeoff":
                alt = int(round(max(1.0, min(120.0, float(payload.get("alt", 5.0))))))
                if d.state == "connected":
                    def _after_arm():
                        d.takeOff(alt, blocking=False, callback=lambda: self._add_log("INFO", f"En el aire a {alt}m"))
                    if not d.arm(blocking=False, callback=_after_arm):
                        return False, "No se pudo iniciar el armado previo al despegue"
                    self._add_log("CMD", f"Armando y despegando a {alt} m...")
                    return True, f"Armando y despegando a {alt} m"
                ok = d.takeOff(alt, blocking=False, callback=lambda: self._add_log("INFO", f"En el aire a {alt}m"))
                return (True, f"Despegando a {alt} m...") if ok else (False, f"Estado actual incompatible: {d.state}")
            if action == "land":
                ok = d.land(blocking=False, callback=lambda: self._add_log("INFO", "Aterrizaje completado"))
                return (True, "Aterrizando...") if ok else (False, "El dron no está en vuelo")
            if action == "rtl":
                ok = d.RTL(blocking=False, callback=lambda: self._add_log("INFO", "Retorno RTL completado"))
                return (True, "Ejecutando RTL...") if ok else (False, "El dron no está en vuelo")
            if action == "set_mode":
                mode = str(payload.get("mode", "GUIDED")).upper()
                threading.Thread(target=d.setFlightMode, args=(mode,), daemon=True).start()
                self._add_log("MODE", f"Solicitando modo {mode}")
                return True, f"Cambiando a modo {mode}"
            if action == "goto":
                lat = float(payload["lat"])
                lon = float(payload["lon"])
                alt = float(payload.get("alt") or max(2.0, d.alt))
                d.goto(lat, lon, alt, blocking=False, callback=lambda: self._add_log("NAV", "Punto GoTo alcanzado"))
                self._add_log("NAV", f"Guided GoTo ({lat:.6f}, {lon:.6f}) @ {alt:.1f}m")
                return True, "Navegando al punto seleccionado"
            if action == "go":
                direction = str(payload.get("direction", "Stop"))
                d.go(direction)
                self._add_log("NAV", f"Navegación: {direction}")
                return True, f"Dirección: {direction}"
            if action == "manual_vel":
                with self._lock:
                    armed_now = self._mav_extra["armed"] if self._mav_extra["armed"] is not None else (
                        d.state in ("armed", "takingOff", "flying", "returning", "landing")
                    )
                    fence_breached = bool(self._mav_extra["fence_breached"])
                    f_enable = int(self.params_db.get("FENCE_ENABLE", 0))
                    f_alt_max = float(self.params_db.get("FENCE_ALT_MAX", 120.0))
                    f_alt_min = float(self.params_db.get("FENCE_ALT_MIN", 0.0))
                    f_margin = float(self.params_db.get("FENCE_MARGIN", 2.0))
                    p_up = float(self.params_db.get("PILOT_SPEED_UP", 250.0)) / 100.0
                    p_dn = float(self.params_db.get("PILOT_SPEED_DN", 150.0)) / 100.0

                mode_now = str(d.flightMode or "").upper()
                if not armed_now or float(d.alt or 0.0) < 0.3:
                    return False, "Despega primero para usar control por teclado"
                if fence_breached or mode_now in ("RTL", "LAND", "BRAKE", "AUTO"):
                    return False, f"Prioridad de seguridad/Geofence activa ({mode_now})"

                vx_n = max(-1.0, min(1.0, float(payload.get("vx", 0.0))))
                vy_n = max(-1.0, min(1.0, float(payload.get("vy", 0.0))))
                vz_n = max(-1.0, min(1.0, float(payload.get("vz", 0.0))))
                yr_n = max(-1.0, min(1.0, float(payload.get("yaw_rate", 0.0))))
                h_mag = math.hypot(vx_n, vy_n)
                if h_mag > 1.0:
                    vx_n /= h_mag
                    vy_n /= h_mag

                spd = max(0.5, float(d.navSpeed or 1.0))
                max_up = max(0.5, min(3.0, p_up if p_up > 0 else 2.5))
                max_dn = max(0.5, min(2.5, p_dn if p_dn > 0 else 1.5))
                vx = vx_n * spd
                vy = vy_n * spd
                vz = (vz_n * max_dn) if vz_n > 0 else (vz_n * max_up)
                yaw_rate_rad = math.radians(yr_n * 45.0)

                cur_alt = float(d.alt or 0.0)
                if f_enable and f_alt_max > 0 and vz < 0 and cur_alt >= (f_alt_max - max(0.5, f_margin)):
                    vz = 0.0
                if vz > 0 and cur_alt <= max(0.6, f_alt_min):
                    vz = 0.0

                # Detener thread de dron_nav para evitar conflictos de comandos
                d._stopGo()
                msg = mavutil.mavlink.MAVLink_set_position_target_local_ned_message(
                    10,
                    d.vehicle.target_system,
                    d.vehicle.target_component,
                    mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                    0b0000011111000111,  # vx, vy, vz + yaw_rate habilitados
                    0, 0, 0,
                    vx, vy, vz,
                    0, 0, 0,
                    0, yaw_rate_rad,
                )
                d.vehicle.mav.send(msg)
                return True, "OK"
            if action == "set_speed":
                spd = max(0.5, float(payload.get("speed", 5.0)))
                threading.Thread(target=d.changeNavSpeed, args=(spd,), daemon=True).start()
                self._add_log("CMD", f"Velocidad de navegación: {spd:.1f} m/s")
                return True, f"Velocidad: {spd:.1f} m/s"
            if action == "change_altitude":
                alt = int(round(max(1.0, min(120.0, float(payload.get("alt", 10.0))))))
                ok = d.change_altitude(alt, blocking=False, callback=lambda: self._add_log("INFO", f"Altitud {alt}m alcanzada"))
                return (True, f"Cambiando altitud a {alt} m") if ok else (False, "El dron debe estar volando")
            if action == "change_heading":
                deg = float(payload.get("heading", 0.0))
                if payload.get("relative"):
                    cw_dir = "cw" if int(payload.get("dir", 1)) >= 0 else "ccw"
                    d.rotate(deg, direction=cw_dir, blocking=False)
                else:
                    d.changeHeading(int(deg), blocking=False)
                return True, f"Cambiando rumbo a {deg:.0f}°"
            if action == "fix_heading":
                if payload.get("locked", True):
                    d.fixHeading()
                    return True, "Heading fijado"
                d.unfixHeading()
                return True, "Heading liberado"
            if action == "set_home":
                self._mav_extra["home_lat"] = float(payload["lat"])
                self._mav_extra["home_lon"] = float(payload["lon"])
                return True, "Referencia Home local actualizada"
        except Exception as exc:
            self._add_log("ERROR", f"Fallo en comando {action}: {exc}")
            return False, str(exc)

        return False, f"Comando no soportado: {action}"

    # ----------------- Misiones (Flight Plan) -----------------
    def upload_mission(self, mission: Dict[str, Any]) -> Tuple[bool, str]:
        if self.backend_mode == "disconnected":
            return False, "Conecta con el dron antes de subir una misión"

        self._last_mission = mission
        if self.backend_mode == "sim":
            self.sim.mission = mission
            n = len(mission.get("waypoints", []))
            self._add_log("MISSION", f"Misión cargada en Simulador: {n} items, despegue {mission.get('takeOffAlt', 10)}m")
            return True, f"Misión de {n} waypoints subida al dron"

        # Adaptar waypoints al formato exacto de dronLink
        dl_mission = {
            "speed": float(mission.get("speed", 5.0)),
            "takeOffAlt": float(mission.get("takeOffAlt", 10.0)),
            "waypoints": [],
        }
        skipped = 0
        for wp in mission.get("waypoints", []):
            cmd = wp.get("cmd", "WAYPOINT")
            if cmd == "CONDITION_YAW":
                dl_mission["waypoints"].append({"rotAbs": float(wp.get("param1", 0))})
            elif cmd in ("WAYPOINT", "LOITER_TIME"):
                dl_mission["waypoints"].append({
                    "lat": float(wp["lat"]),
                    "lon": float(wp["lon"]),
                    "alt": float(wp.get("alt", dl_mission["takeOffAlt"])),
                })
            else:
                skipped += 1

        self.dron.uploadMission(dl_mission, blocking=True)
        msg = f"Misión subida al autopiloto ({len(dl_mission['waypoints'])} waypoints)"
        if skipped:
            msg += f" — {skipped} comando(s) RTL/LAND finales gestionados automáticamente por ArduPilot"
        self._add_log("MISSION", msg)
        return True, msg

    def download_mission(self) -> Tuple[bool, Any]:
        if self.backend_mode == "disconnected":
            return False, "Sin conexión activa"
        if self.backend_mode == "sim":
            return True, self.sim.mission
        raw = self.dron.getMission(blocking=True)
        if not raw:
            return True, {"speed": 5.0, "takeOffAlt": 10.0, "waypoints": []}
        tk_alt = float(raw.get("takeOffAlt", 10.0))
        norm_wps = []
        for wp in raw.get("waypoints", []):
            if "rotAbs" in wp:
                norm_wps.append({"cmd": "CONDITION_YAW", "lat": 0.0, "lon": 0.0, "alt": tk_alt, "delay": 0.0, "param1": float(wp["rotAbs"])})
            elif "rotRel" in wp:
                norm_wps.append({"cmd": "CONDITION_YAW", "lat": 0.0, "lon": 0.0, "alt": tk_alt, "delay": 0.0, "param1": float(wp["rotRel"])})
            else:
                norm_wps.append({
                    "cmd": "WAYPOINT",
                    "lat": float(wp.get("lat", 0.0)),
                    "lon": float(wp.get("lon", 0.0)),
                    "alt": float(wp.get("alt", tk_alt)),
                    "delay": 0.0,
                    "param1": 0.0,
                })
        mission = {"speed": float(raw.get("speed", 5.0)), "takeOffAlt": tk_alt, "waypoints": norm_wps}
        self._add_log("MISSION", f"Misión leída del autopiloto ({len(norm_wps)} WPs)")
        return True, mission

    def start_mission(self, use_flight_plan_exec: bool = False) -> Tuple[bool, str]:
        if self.backend_mode == "disconnected":
            return False, "Sin conexión activa"
        if self.backend_mode == "sim":
            return self.sim.start_mission()
        if use_flight_plan_exec and self._last_mission.get("waypoints"):
            self.dron.executeFlightPlan(
                self._last_mission,
                blocking=False,
                inWaypoint=lambda idx, wp: self._add_log("MISSION", f"Alcanzado WP #{idx + 1}"),
                callback=lambda: self._add_log("MISSION", "Plan de vuelo finalizado"),
            )
            return True, "Ejecutando plan de vuelo guiado..."
        self.dron.executeMission(
            blocking=False,
            callback=lambda: self._add_log("MISSION", "Misión AUTO completada"),
        )
        self._add_log("MISSION", "Orden MAV_CMD_MISSION_START enviada")
        return True, "Misión iniciada en el autopiloto"

    # Exportación / Importación QGC WPL 110 (formato nativo de Mission Planner)
    @staticmethod
    def export_qgc_waypoints(mission: Dict[str, Any], home_lat: float, home_lon: float) -> str:
        lines = ["QGC WPL 110"]
        tk_alt = float(mission.get("takeOffAlt", 10.0))
        # Seq 0: Home
        lines.append(f"0\t1\t0\t16\t0\t0\t0\t0\t{home_lat:.7f}\t{home_lon:.7f}\t12.000000\t1")
        # Seq 1: Takeoff
        lines.append(f"1\t0\t3\t22\t0\t0\t0\t0\t{home_lat:.7f}\t{home_lon:.7f}\t{tk_alt:.6f}\t1")
        seq = 2
        cmd_codes = {"WAYPOINT": 16, "LOITER_TIME": 19, "RTL": 20, "LAND": 21, "CONDITION_YAW": 115}
        for wp in mission.get("waypoints", []):
            cmd_name = wp.get("cmd", "WAYPOINT")
            code = cmd_codes.get(cmd_name, 16)
            p1 = float(wp.get("delay", wp.get("param1", 0.0)))
            lat = float(wp.get("lat", home_lat))
            lon = float(wp.get("lon", home_lon))
            alt = float(wp.get("alt", tk_alt))
            lines.append(f"{seq}\t0\t3\t{code}\t{p1:.2f}\t0\t0\t0\t{lat:.7f}\t{lon:.7f}\t{alt:.6f}\t1")
            seq += 1
        # Final RTL
        lines.append(f"{seq}\t0\t3\t20\t0\t0\t0\t0\t0.0000000\t0.0000000\t0.000000\t1")
        return "\n".join(lines) + "\n"

    @staticmethod
    def import_qgc_waypoints(text: str) -> Dict[str, Any]:
        lines = [ln.strip() for ln in text.splitlines() if ln.strip() and not ln.strip().startswith("#")]
        if not lines:
            raise ValueError("Archivo vacío")
        # Permitir también JSON directo
        if lines[0].startswith("{"):
            return json.loads(text)
        takeoff_alt = 10.0
        wps = []
        code_names = {16: "WAYPOINT", 19: "LOITER_TIME", 20: "RTL", 21: "LAND", 115: "CONDITION_YAW"}
        data_lines = lines[1:] if lines[0].startswith("QGC WPL") else lines
        for idx, ln in enumerate(data_lines):
            parts = ln.split()
            if len(parts) < 11:
                continue
            seq = int(parts[0])
            cmd = int(parts[3])
            p1 = float(parts[4])
            lat = float(parts[8])
            lon = float(parts[9])
            alt = float(parts[10])
            if seq == 0:
                continue
            if cmd == 22:
                takeoff_alt = alt if alt > 0 else 10.0
            elif cmd == 20 and idx == len(data_lines) - 1 and lat == 0.0 and lon == 0.0:
                continue  # RTL automático final
            else:
                wps.append({
                    "cmd": code_names.get(cmd, "WAYPOINT"),
                    "lat": lat,
                    "lon": lon,
                    "alt": alt if alt > 0 else takeoff_alt,
                    "delay": p1,
                    "param1": p1,
                })
        return {"speed": 5.0, "takeOffAlt": takeoff_alt, "waypoints": wps}

    # ----------------- Geofence / Escenarios -----------------
    def upload_scenario(self, scenario: List[Dict[str, Any]], max_alt: float = 120.0, action: str = "BRAKE", enabled: bool = True) -> Tuple[bool, str]:
        if self.backend_mode == "disconnected":
            return False, "Conecta con el dron para aplicar el Geofence"

        self.sim.scenario = scenario
        self.sim.fence_max_alt = float(max_alt)
        self.sim.fence_action = action.upper()
        self.sim.fence_enabled = bool(enabled)

        if self.backend_mode == "sim":
            self._add_log("FENCE", f"Geofence activo ({len(scenario)} zonas, máx {max_alt:.0f}m, acción {action})")
            return True, f"Escenario Geofence cargado ({len(scenario)} zonas)"

        if not scenario:
            return False, "Añade al menos un polígono o círculo de inclusión"

        fence_action_map = {"REPORT": 0, "RTL": 1, "LAND": 2, "BRAKE": 3}
        fence_params = [
            {"ID": "FENCE_ENABLE", "Value": 1.0 if enabled else 0.0},
            {"ID": "FENCE_ACTION", "Value": float(fence_action_map.get(action.upper(), 1))},
            {"ID": "FENCE_ALT_MAX", "Value": float(max_alt)},
        ]
        self.dron.setParams(fence_params, blocking=False)
        self.dron.setScenario(
            scenario,
            blocking=False,
            callback=lambda: self._add_log("FENCE", "Escenario Geofence escrito en el autopiloto"),
        )
        return True, "Enviando escenario Geofence al autopiloto..."

    def download_scenario(self) -> Tuple[bool, Any]:
        if self.backend_mode == "disconnected":
            return False, "Sin conexión activa"
        if self.backend_mode == "sim":
            return True, self.sim.scenario
        sc = self.dron.getScenario()
        return True, sc or []

    # ----------------- Parámetros ArduPilot -----------------
    def get_parameters_list(self, search: str = "", group: str = "") -> Dict[str, Any]:
        q = (search or "").strip().upper()
        g_filter = (group or "").strip()
        items = []
        groups_count: Dict[str, int] = {}

        with self._lock:
            params_snapshot = sorted(self.params_db.items())
        for name, val in params_snapshot:
            grp = classify_param_group(name)
            groups_count[grp] = groups_count.get(grp, 0) + 1
            unit = PARAM_DESCRIPTIONS[name][1] if name in PARAM_DESCRIPTIONS else ""
            desc = PARAM_DESCRIPTIONS[name][2] if name in PARAM_DESCRIPTIONS else f"Parámetro ArduPilot {name}"

            if g_filter and grp != g_filter:
                continue
            if q and (q not in name.upper() and q not in desc.upper() and q not in grp.upper()):
                continue

            items.append({
                "name": name,
                "value": val,
                "group": grp,
                "unit": unit,
                "description": desc,
            })

        return {
            "total": len(self.params_db),
            "filtered": len(items),
            "groups": [{"name": k, "count": groups_count[k]} for k in sorted(groups_count.keys())],
            "params": items[:400],  # paginación ligera para respuesta instantánea
        }

    def update_parameters(self, updates: List[Dict[str, Any]]) -> Tuple[bool, str]:
        if not updates:
            return False, "No hay cambios para escribir"

        applied = []
        with self._lock:
            for item in updates:
                pid = str(item["ID"]).strip()
                val = float(item["Value"])
                self.params_db[pid] = val
                applied.append({"ID": pid, "Value": val})

                # Reflejar parámetros clave en el simulador en vivo
                if pid in ("WPNAV_SPEED", "WP_SPD"):
                    self.sim.nav_speed = max(0.5, val / 100.0)
                elif pid == "FENCE_ALT_MAX":
                    self.sim.fence_max_alt = max(5.0, val)
                elif pid == "FENCE_ENABLE":
                    self.sim.fence_enabled = bool(int(val))

        if self.backend_mode == "mavlink" and self.dron is not None:
            self.dron.setParams(
                applied,
                blocking=False,
                callback=lambda: self._add_log("PARAM", f"{len(applied)} parámetros confirmados por el autopiloto"),
            )
            return True, f"Escribiendo {len(applied)} parámetros en el autopiloto..."

        self._add_log("PARAM", f"Actualizados {len(applied)} parámetros ({', '.join(x['ID'] for x in applied[:4])})")
        return True, f"{len(applied)} parámetros guardados"

    def import_param_text(self, text: str, log_event: bool = True) -> int:
        count = 0
        imported: List[Dict[str, Any]] = []
        with self._lock:
            for raw_line in text.splitlines():
                line = raw_line.strip()
                if not line or line.startswith("#"):
                    continue
                sep = "," if "," in line else None
                parts = line.split(sep) if sep else line.split()
                if len(parts) >= 2:
                    name = parts[0].strip()
                    try:
                        val = float(parts[1].strip())
                        self.params_db[name] = val
                        imported.append({"ID": name, "Value": val})
                        count += 1
                    except ValueError:
                        continue
        if count > 0 and self.backend_mode == "mavlink" and self.dron is not None:
            self.dron.setParams(imported, blocking=False)
        if log_event:
            self._add_log("PARAM", f"Importados {count} parámetros desde archivo .param")
        return count

    def export_param_text(self) -> str:
        header = f"# SASP Mission Planner Parameter File\n# Exported: {datetime.now().isoformat(timespec='seconds')}\n"
        with self._lock:
            items = sorted(self.params_db.items())
        body = "\n".join(
            f"{k},{int(v) if float(v).is_integer() else round(float(v), 6)}"
            for k, v in items
        )
        return header + body + "\n"

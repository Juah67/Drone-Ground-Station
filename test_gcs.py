import time
from fastapi.testclient import TestClient

import app as gcs_app
from backend.drone_manager import DRONLINK_AVAILABLE


def run_tests():
    assert DRONLINK_AVAILABLE, "dronLink should be importable"
    client = TestClient(gcs_app.app)

    # 1. Static UI assets
    r_idx = client.get("/")
    assert r_idx.status_code == 200 and "MISSION PLANNER" in r_idx.text
    assert client.get("/static/styles.css").status_code == 200
    assert client.get("/static/app.js").status_code == 200
    print("[OK] Interfaz HTML/CSS/JS servida correctamente")

    # 2. Links & Scenarios discovery
    r_links = client.get("/api/links").json()
    assert any(l["value"] == "tcp:127.0.0.1:5763" for l in r_links["links"])
    scenario_names = [s["name"] for s in r_links["scenarios"]]
    assert "juego1" in scenario_names and "ejemplo3" in scenario_names
    print(f"[OK] Enlaces y escenarios detectados: {scenario_names}")

    # 3. Parameters loaded from parametrillos.param
    r_params = client.get("/api/params").json()
    assert r_params["total"] > 1000, f"Expected >1000 params, got {r_params['total']}"
    r_search = client.get("/api/params?search=ATC_RAT_PIT_P").json()
    assert r_search["filtered"] >= 1
    r_upd = client.post("/api/params/update", json={"updates": [{"ID": "WPNAV_SPEED", "Value": 800}]}).json()
    assert r_upd["ok"] is True
    r_exp = client.get("/api/params/export")
    assert r_exp.status_code == 200 and "WPNAV_SPEED,800" in r_exp.text
    print(f"[OK] Banco de parámetros verificado ({r_params['total']} parámetros de ArduPilot)")

    # 4. Graceful non-hanging error if SITL is offline on TCP 57699
    r_bad_tcp = client.post("/api/connect", json={"connection_string": "tcp:127.0.0.1:57699", "baud": 115200}).json()
    assert r_bad_tcp["ok"] is False
    print("[OK] Pre-chequeo rápido TCP evita bloqueos si SITL está cerrado")

    # 5. Connect to Internal Physics Simulator & WebSocket stream
    r_conn = client.post("/api/connect", json={"connection_string": "sim:eetac", "baud": 115200}).json()
    assert r_conn["ok"] is True

    with client.websocket_connect("/ws/telemetry") as ws:
        snap0 = ws.receive_json()
        assert snap0["connected"] is True and snap0["backend"] == "sim"
    print("[OK] Stream WebSocket /ws/telemetry operativo")

    # 6. Takeoff & Flight Kinematics check
    r_tko = client.post("/api/command", json={"action": "takeoff", "payload": {"alt": 6.0}}).json()
    assert r_tko["ok"] is True
    time.sleep(1.2)
    snap_air = client.get("/api/telemetry").json()
    assert snap_air["armed"] is True and snap_air["alt"] > 1.0, f"Drone did not climb: {snap_air}"

    # Navigate North
    r_go = client.post("/api/command", json={"action": "go", "payload": {"direction": "North"}}).json()
    assert r_go["ok"] is True
    time.sleep(0.6)
    snap_nav = client.get("/api/telemetry").json()
    assert snap_nav["groundSpeed"] > 0.3
    print(f"[OK] Cinemática de vuelo verificada: Alt={snap_nav['alt']}m, GS={snap_nav['groundSpeed']}m/s, Pitch={snap_nav['pitch']}°")

    # 7. Mission Upload, QGC WPL 110 Export/Import & Geofence Upload
    sample_mission = {
        "speed": 7.0,
        "takeOffAlt": 10.0,
        "waypoints": [
            {"cmd": "WAYPOINT", "lat": 41.27650, "lon": 1.98875, "alt": 12.0, "delay": 0},
            {"cmd": "WAYPOINT", "lat": 41.27645, "lon": 1.98890, "alt": 14.0, "delay": 2},
        ],
    }
    assert client.post("/api/mission/upload", json=sample_mission).json()["ok"] is True
    qgc_txt = client.post("/api/mission/export", json=sample_mission).json()["content"]
    assert qgc_txt.startswith("QGC WPL 110")
    reimported = client.post("/api/mission/import", json={"content": qgc_txt}).json()
    assert reimported["ok"] is True and len(reimported["mission"]["waypoints"]) == 2

    juego1 = next(s["scenario"] for s in r_links["scenarios"] if s["name"] == "juego1")
    assert client.post("/api/geofence/upload", json={"scenario": juego1, "max_alt": 50, "action": "BRAKE", "enabled": True}).json()["ok"] is True
    print("[OK] Planificador de Misión (.waypoints QGC WPL 110) y Geofence EETAC verificados")

    client.post("/api/disconnect")

    # 8. Malformed TCP port returns clean error instead of HTTP 500
    r_malformed = client.post("/api/connect", json={"connection_string": "tcp:127.0.0.1:notaport", "baud": 115200}).json()
    assert r_malformed["ok"] is False
    print("[OK] Puerto TCP malformado manejado sin excepción")

    # 9. Mocked MAVLink / dronLink unit checks (int alt, mission normalization, fence params)
    from types import SimpleNamespace
    from dronLink.modules.dron_takeOff import _checkAltitudeReached

    assert _checkAltitudeReached(None, SimpleNamespace(relative_alt=6000), 6.0) is True
    assert _checkAltitudeReached(None, SimpleNamespace(relative_alt=2000), 6.0) is False

    calls = {"takeOff": [], "change_altitude": [], "setParams": [], "uploadMission": []}

    class FakeDron:
        state = "flying"
        alt = 5.0
        lat = 41.2764
        lon = 1.9886
        heading = 90.0
        groundSpeed = 0.0
        voltage_battery = 15.2
        current_battery = 1.0
        battery_remaining = 95
        flightMode = "GUIDED"
        navSpeed = 5.0

        def takeOff(self, alt, blocking=True, callback=None):
            calls["takeOff"].append(alt)
            return True

        def change_altitude(self, alt, blocking=True, callback=None):
            calls["change_altitude"].append(alt)
            return True

        def setParams(self, params, blocking=True, callback=None):
            calls["setParams"].append(params)

        def setScenario(self, scenario, blocking=True, callback=None):
            pass

        def uploadMission(self, mission, blocking=True, callback=None):
            calls["uploadMission"].append(mission)

        def getMission(self, blocking=True):
            return {"speed": 5.0, "takeOffAlt": 12.0, "waypoints": [{"lat": 41.2765, "lon": 1.9887, "alt": 12.0}, {"rotAbs": 90.0}]}

    dm = gcs_app.manager
    dm.backend_mode = "mavlink"
    dm.dron = FakeDron()
    try:
        assert dm.execute_command("takeoff", {"alt": 7.6})[0] is True
        assert isinstance(calls["takeOff"][0], int) and calls["takeOff"][0] == 8
        assert dm.execute_command("change_altitude", {"alt": 12.4})[0] is True
        assert isinstance(calls["change_altitude"][0], int) and calls["change_altitude"][0] == 12
        assert dm.upload_scenario(juego1, max_alt=45.0, action="RTL", enabled=True)[0] is True
        assert any(p["ID"] == "FENCE_ALT_MAX" and p["Value"] == 45.0 for p in calls["setParams"][0])
        assert dm.upload_mission(sample_mission)[0] is True
        assert len(calls["uploadMission"][0]["waypoints"]) == 2
        ok_dl, dl_m = dm.download_mission()
        assert ok_dl and dl_m["waypoints"][0]["cmd"] == "WAYPOINT" and dl_m["waypoints"][1]["cmd"] == "CONDITION_YAW"
    finally:
        dm.backend_mode = "disconnected"
        dm.dron = None
    print("[OK] Pruebas unitarias MAVLink/dronLink verificadas")

    print("\n=== TODAS LAS PRUEBAS PASARON CON ÉXITO ===")


if __name__ == "__main__":
    run_tests()

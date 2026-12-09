import argparse
import asyncio
import os
import shutil
import socket
import subprocess
import threading
import time
import webbrowser
from pathlib import Path
from typing import Any, Dict, List, Optional

import uvicorn
from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from backend.drone_manager import DroneManager

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"

app = FastAPI(title="SASP Mission Planner GCS", version="2.0.0")
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

manager = DroneManager()


class ConnectRequest(BaseModel):
    connection_string: str = "sim:eetac"
    baud: int = 115200


class CommandRequest(BaseModel):
    action: str
    payload: Dict[str, Any] = {}


class MissionPayload(BaseModel):
    speed: float = 5.0
    takeOffAlt: float = 10.0
    waypoints: List[Dict[str, Any]] = []


class MissionImportRequest(BaseModel):
    content: str


class MissionStartRequest(BaseModel):
    use_flight_plan_exec: bool = False


class GeofencePayload(BaseModel):
    scenario: List[Dict[str, Any]] = []
    max_alt: float = 120.0
    action: str = "BRAKE"
    enabled: bool = True


class ParamsUpdateRequest(BaseModel):
    updates: List[Dict[str, Any]]


class ParamsImportRequest(BaseModel):
    content: str


@app.get("/")
async def index():
    return FileResponse(str(STATIC_DIR / "index.html"))


@app.get("/api/links")
async def get_links():
    links = await asyncio.to_thread(manager.list_available_links)
    scenarios = await asyncio.to_thread(manager.list_saved_scenarios)
    return {
        "links": links,
        "scenarios": scenarios,
    }


@app.get("/api/telemetry")
async def get_telemetry():
    return manager.get_telemetry_snapshot()


@app.post("/api/connect")
async def api_connect(req: ConnectRequest):
    ok, message = await asyncio.to_thread(manager.connect, req.connection_string, req.baud)
    return {"ok": ok, "message": message, "telemetry": manager.get_telemetry_snapshot()}


@app.post("/api/disconnect")
async def api_disconnect():
    ok, message = await asyncio.to_thread(manager.disconnect)
    return {"ok": ok, "message": message, "telemetry": manager.get_telemetry_snapshot()}


@app.post("/api/command")
async def api_command(req: CommandRequest):
    ok, message = await asyncio.to_thread(manager.execute_command, req.action, req.payload)
    return {"ok": ok, "message": message}


@app.post("/api/mission/upload")
async def api_mission_upload(req: MissionPayload):
    ok, message = await asyncio.to_thread(manager.upload_mission, req.model_dump())
    return {"ok": ok, "message": message}


@app.get("/api/mission/download")
async def api_mission_download():
    ok, result = await asyncio.to_thread(manager.download_mission)
    if not ok:
        return {"ok": False, "message": result}
    return {"ok": True, "mission": result}


@app.post("/api/mission/start")
async def api_mission_start(req: MissionStartRequest):
    ok, message = await asyncio.to_thread(manager.start_mission, req.use_flight_plan_exec)
    return {"ok": ok, "message": message}


@app.post("/api/mission/export")
async def api_mission_export(req: MissionPayload):
    snap = manager.get_telemetry_snapshot()
    txt = manager.export_qgc_waypoints(req.model_dump(), snap["homeLat"], snap["homeLon"])
    return {"ok": True, "content": txt}


@app.post("/api/mission/import")
async def api_mission_import(req: MissionImportRequest):
    try:
        mission = manager.import_qgc_waypoints(req.content)
        return {"ok": True, "mission": mission}
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"Formato de misión inválido: {exc}")


@app.get("/api/scenarios")
async def api_scenarios():
    return {"scenarios": manager.list_saved_scenarios()}


@app.post("/api/geofence/upload")
async def api_geofence_upload(req: GeofencePayload):
    ok, message = await asyncio.to_thread(
        manager.upload_scenario, req.scenario, req.max_alt, req.action, req.enabled
    )
    return {"ok": ok, "message": message}


@app.get("/api/geofence/download")
async def api_geofence_download():
    ok, result = await asyncio.to_thread(manager.download_scenario)
    if not ok:
        return {"ok": False, "message": result}
    return {"ok": True, "scenario": result}


@app.get("/api/params")
async def api_get_params(search: str = Query(""), group: str = Query("")):
    return await asyncio.to_thread(manager.get_parameters_list, search, group)


@app.post("/api/params/update")
async def api_update_params(req: ParamsUpdateRequest):
    ok, message = await asyncio.to_thread(manager.update_parameters, req.updates)
    return {"ok": ok, "message": message}


@app.post("/api/params/import")
async def api_import_params(req: ParamsImportRequest):
    count = await asyncio.to_thread(manager.import_param_text, req.content, True)
    return {"ok": True, "count": count, "message": f"Importados {count} parámetros"}


@app.get("/api/params/export")
async def api_export_params():
    return PlainTextResponse(
        content=manager.export_param_text(),
        headers={"Content-Disposition": 'attachment; filename="sasp_ardupilot.param"'},
    )


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            await ws.send_json(manager.get_telemetry_snapshot())
            await asyncio.sleep(0.08)  # ~12.5 Hz fluido
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


def find_free_port(preferred: int = 8765) -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        if s.connect_ex(("127.0.0.1", preferred)) != 0:
            return preferred
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def launch_desktop_window(url: str):
    time.sleep(0.9)
    candidates = [
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        shutil.which("msedge"),
        shutil.which("chrome"),
    ]
    for exe in candidates:
        if exe and os.path.exists(exe):
            try:
                subprocess.Popen([exe, f"--app={url}", "--window-size=1480,920"])
                return
            except Exception:
                continue
    webbrowser.open(url)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="SASP Mission Planner Ground Control Station")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true", help="No abrir ventana automáticamente")
    args = parser.parse_args()

    port = find_free_port(args.port)
    url = f"http://{args.host}:{port}"
    print(f"\n=======================================================")
    print(f"  SASP MISSION PLANNER — ESTACIÓN DE TIERRA")
    print(f"  Interfaz activa en: {url}")
    print(f"=======================================================\n")

    if not args.no_browser:
        threading.Thread(target=launch_desktop_window, args=(url,), daemon=True).start()

    uvicorn.run(app, host=args.host, port=port, log_level="warning")

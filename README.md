# Drone Ground Station (Mission Planner Style)

Estación de Tierra (GCS) en **Python + FastAPI + WebSockets** con estética plana suiza, diseñada sobre **dronLink / MAVLink** para operar tanto con controladoras reales (puerto serie `COM` como Cube Orange+, o simulador `SITL` por TCP/UDP) como mediante su **simulador físico interno** integrado.

## Funcionalidades principales

- **Vuelo y PFD HUD**: horizonte artificial vectorial en tiempo real (pitch, roll, rumbo, velocidad y altitud), mapa interactivo (Satélite, Mapa, Claro), telemetría en vivo por WebSocket (`/ws/telemetry`), mandos de armado/despegue/RTL/aterrizaje, navegación 3×3 y control por teclado (`WASD`), gráfica de telemetría y consola MAVLink.
- **Plan de Vuelo**: editor visual de waypoints arrastrables sobre el mapa, tabla secuencial de comandos (`WAYPOINT`, `LOITER_TIME`, `CONDITION_YAW`, `LAND`, `RTL`), generadores automáticos de grilla fotogramétrica y órbita 360°, sincronización con el autopiloto e importación/exportación en formato `QGC WPL 110` (`.waypoints`).
- **Geofence y Escenarios**: dibujo de polígonos de inclusión y polígonos/círculos de exclusión, reglas ante violación (`BRAKE`, `RTL`, `REPORT`) y escenarios precargados en `data/scenarios/`.
- **Parámetros ArduPilot**: buscador y edición agrupada por subsistemas sobre más de 1.000 parámetros reales precargados desde `data/parametrillos.param`, con importación y exportación `.param`.
- **Detección de Enlaces**: escaneo automático de puertos serie `COM` (vía `pyserial`), enlaces `TCP/UDP` para SITL y **Simulador Interno** sin hardware externo.

## Instalación

```bash
pip install -r requirements.txt
```

## Ejecución

Desde la carpeta del proyecto:

```bash
python app.py
```

En Windows también puedes hacer doble clic en `lanzar_mission_planner.bat`. La aplicación arrancará el servidor local y abrirá automáticamente una ventana de escritorio.

## Pruebas

```bash
python test_gcs.py
```

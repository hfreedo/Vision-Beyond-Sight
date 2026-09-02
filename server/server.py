# -*- coding: utf-8 -*-
"""
Servidor Local para Bastón Inteligente & Radar Táctico
Provee API REST y WebSocket en tiempo real para conectar el microcontrolador
(Arduino Nano / ESP32 / HC-06 Bluetooth) con la Interfaz Gráfica de Radar.
"""

import os
import sys
import time
import json
import math
import asyncio
import argparse
import re
from typing import Set, Dict, Any, Optional
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Query, HTTPException
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse, JSONResponse

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

# Patrones de tramas de telemetría
EST_RE = re.compile(r"^EST\s+(.*)$")
MAPEO_RE = re.compile(r"^MAPEO\s+(.*)$")
DBG_RE = re.compile(r"^DBG\s+(.*)$")
GIRO_RE = re.compile(r"^GIRO\s+(.*)$")

import webbrowser
import threading

app = FastAPI(title="Vision Beyond Sight - Servidor Asistivo", description="Servidor de Telemetría y Cobertura Espacial para Bastón Inteligente")

# Soporte para ejecución en script normal o ejecutable congelado con PyInstaller
if getattr(sys, 'frozen', False):
    base_dir = Path(sys._MEIPASS)
    STATIC_DIR = base_dir / "static"
    if not STATIC_DIR.exists():
        STATIC_DIR = base_dir / "server" / "static"
    if not STATIC_DIR.exists():
        STATIC_DIR = Path(sys.executable).parent / "static"
else:
    STATIC_DIR = Path(__file__).resolve().parent / "static"

# Estado global
class AppState:
    def __init__(self):
        self.clients: Set[WebSocket] = set()
        self.serial_conn: Optional[Any] = None
        self.serial_port: Optional[str] = None
        self.baudrate: int = 115200
        self.is_connected: bool = False
        self.simulation_mode: bool = False
        self.serial_task: Optional[asyncio.Task] = None
        self.sim_task: Optional[asyncio.Task] = None
        self.last_telemetry: Dict[str, Any] = {
            "timestamp": time.time(),
            "source": "init",
            "modo": 0,
            "frente": 120.0,
            "suelo": 35.0,
            "ref": 35.0,
            "incl": 5.0,
            "est": 1.2,
            "caida": False,
            "riesgo": False,
            "reposo": True,
            "desnivel": False,
            "dir": 0,
            "ancho": False,
            "mute": False,
            "yaw": 0.0,
            "pitch": 0.0,
            "roll": 0.0,
            "servo_ang": 90,
            "dist_cm": 120.0
        }

state = AppState()


def parse_kv(cadena: str) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for tok in cadena.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            # Intento de conversión numérica
            try:
                if "." in v:
                    out[k] = float(v)
                else:
                    out[k] = int(v)
            except ValueError:
                if v.lower() in ("true", "t"):
                    out[k] = True
                elif v.lower() in ("false", "f"):
                    out[k] = False
                else:
                    out[k] = v
    return out


async def broadcast_message(msg_type: str, data: Any):
    if not state.clients:
        return
    payload = json.dumps({"type": msg_type, "data": data})
    to_remove = set()
    for ws in list(state.clients):
        try:
            await ws.send_text(payload)
        except Exception:
            to_remove.add(ws)
    state.clients.difference_update(to_remove)


async def serial_reader_loop():
    """Bucle de lectura asíncrona del puerto serie."""
    print(f"[SERIAL] Iniciando escucha en {state.serial_port} @ {state.baudrate}")
    loop = asyncio.get_event_loop()
    
    while state.is_connected and state.serial_conn and state.serial_conn.is_open:
        try:
            raw_line = await loop.run_in_executor(None, state.serial_conn.readline)
            if not raw_line:
                await asyncio.sleep(0.01)
                continue
            line = raw_line.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            parsed_data = None
            msg_type = "raw"

            m_est = EST_RE.match(line)
            if m_est:
                kv = parse_kv(m_est.group(1))
                state.last_telemetry.update({
                    "timestamp": time.time(),
                    "source": "serial_est",
                    "modo": kv.get("modo", state.last_telemetry["modo"]),
                    "frente": kv.get("frente", state.last_telemetry["frente"]),
                    "suelo": kv.get("suelo", state.last_telemetry["suelo"]),
                    "ref": kv.get("ref", state.last_telemetry["ref"]),
                    "incl": kv.get("incl", state.last_telemetry["incl"]),
                    "est": kv.get("est", state.last_telemetry["est"]),
                    "caida": bool(kv.get("caida", 0)),
                    "riesgo": bool(kv.get("riesgo", 0)),
                    "reposo": bool(kv.get("reposo", 0)),
                    "desnivel": bool(kv.get("desnivel", 0)),
                    "dir": kv.get("dir", state.last_telemetry["dir"]),
                    "ancho": bool(kv.get("ancho", 0)),
                    "mute": bool(kv.get("mute", 0))
                })
                dir_val = state.last_telemetry["dir"]
                state.last_telemetry["servo_ang"] = 52 if dir_val < 0 else (92 if dir_val > 0 else 72)
                state.last_telemetry["dist_cm"] = state.last_telemetry["frente"]
                msg_type = "telemetry"
                parsed_data = state.last_telemetry

            elif MAPEO_RE.match(line):
                kv = parse_kv(MAPEO_RE.match(line).group(1))
                state.last_telemetry.update({
                    "dir": kv.get("dir", state.last_telemetry["dir"]),
                    "ancho": bool(kv.get("ancho", 0)),
                    "dmin": kv.get("dmin", -1)
                })
                msg_type = "mapeo"
                parsed_data = state.last_telemetry

            elif GIRO_RE.match(line):
                kv = parse_kv(GIRO_RE.match(line).group(1))
                state.last_telemetry.update({
                    "yaw": kv.get("yaw", state.last_telemetry["yaw"]),
                    "pitch": kv.get("pitch", state.last_telemetry["pitch"]),
                    "roll": kv.get("roll", state.last_telemetry["roll"]),
                    "servo_ang": kv.get("servo", state.last_telemetry["servo_ang"]),
                    "dist_cm": kv.get("dist", state.last_telemetry["dist_cm"])
                })
                msg_type = "gyro"
                parsed_data = state.last_telemetry

            elif DBG_RE.match(line):
                kv = parse_kv(DBG_RE.match(line).group(1))
                msg_type = "debug"
                parsed_data = kv
            else:
                msg_type = "raw"
                parsed_data = {"line": line}

            await broadcast_message(msg_type, parsed_data)

        except Exception as e:
            print(f"[SERIAL ERROR] {e}")
            await asyncio.sleep(0.1)
            if not state.is_connected:
                break

    print("[SERIAL] Hilo de lectura finalizado.")


async def simulation_loop():
    """Generador sintético de telemetría que replica con exactitud el comportamiento del firmware:
       - Sensor estático al frente en modo VIGILANCIA.
       - Barrido situacional de 3 ángulos solo cuando se solicita (P) o al detectar obstáculo próximo.
       - Chequeo periódico de suelo.
    """
    print("[SIMULATOR] Modo simulación asistiva iniciado: Sensor estático frontal con barrido situacional.")
    t_start = time.time()
    servo_ang = 90
    sweep_in_progress = False
    sweep_step = 0
    sweep_timer = 0
    last_suelo_time = time.time()

    while state.simulation_mode:
        t = time.time() - t_start
        yaw = state.last_telemetry.get("yaw", 0.0)

        # Manejo de Barrido Situacional (si fue solicitado con comando 'P')
        if state.last_telemetry.get("_trigger_sweep", False) and not sweep_in_progress:
            state.last_telemetry["_trigger_sweep"] = False
            sweep_in_progress = True
            sweep_step = 0
            sweep_timer = time.time()
            state.last_telemetry["modo"] = 1  # MAPEO

        if sweep_in_progress:
            # Secuencia de 3 ángulos: 52° (izq) -> 72°/90° (centro) -> 92°/135° (der) -> Suelo -> Frente
            dt_sweep = time.time() - sweep_timer
            if sweep_step == 0:
                servo_ang = 52
                if dt_sweep > 0.35:
                    sweep_step = 1
                    sweep_timer = time.time()
            elif sweep_step == 1:
                servo_ang = 90
                if dt_sweep > 0.35:
                    sweep_step = 2
                    sweep_timer = time.time()
            elif sweep_step == 2:
                servo_ang = 135
                if dt_sweep > 0.35:
                    sweep_step = 3
                    sweep_timer = time.time()
            elif sweep_step == 3:
                servo_ang = 90
                sweep_in_progress = False
                state.last_telemetry["modo"] = 0  # Retorno a VIGILANCIA
        else:
            # En VIGILANCIA normal, el sensor permanece ESTÁTICO al frente (90°)
            servo_ang = 90
            state.last_telemetry["modo"] = 0

        # Obstáculos virtuales fijos en el entorno
        # El ángulo relativo depende del rumbo del bastón (Yaw) + posición del sensor
        rel_angle = (yaw + (servo_ang - 90)) % 360
        dist_cm = -1.0
        
        # Obstáculo 1 en ángulo absoluto ~60° a 85 cm
        # Obstáculo 2 en ángulo absoluto ~175° a 130 cm
        # Obstáculo 3 en ángulo frontal ~350° a 50 cm
        if 48 <= rel_angle <= 72:
            dist_cm = 82.0 + 1.5 * math.sin(t * 2)
        elif 165 <= rel_angle <= 190:
            dist_cm = 128.0 + 3.0 * math.cos(t * 1.5)
        elif 340 <= rel_angle <= 360 or 0 <= rel_angle <= 20:
            dist_cm = 48.0 + 1.0 * math.sin(t * 3)

        stick_tilt = 6.0 + 2.0 * math.sin(t * 2.0)

        # Chequeo periódico de suelo cada 4 segundos
        if time.time() - last_suelo_time > 4.0 and not sweep_in_progress:
            state.last_telemetry["suelo"] = 35.0 + (0.5 * math.sin(t))
            last_suelo_time = time.time()

        state.last_telemetry.update({
            "timestamp": time.time(),
            "source": "simulator",
            "frente": dist_cm if dist_cm > 0 else 180.0,
            "suelo": state.last_telemetry.get("suelo", 35.0),
            "ref": 35.0,
            "incl": round(stick_tilt, 1),
            "est": round(0.75 + 0.25 * math.sin(t), 2),
            "caida": False,
            "riesgo": False,
            "reposo": True,
            "desnivel": False,
            "dir": -1 if servo_ang < 70 else (1 if servo_ang > 110 else 0),
            "ancho": False,
            "mute": state.last_telemetry.get("mute", False),
            "pitch": round(stick_tilt, 1),
            "roll": round(1.2 * math.sin(t * 2.5), 1),
            "servo_ang": servo_ang,
            "dist_cm": round(dist_cm, 1)
        })

        await broadcast_message("telemetry", state.last_telemetry)
        await asyncio.sleep(0.04)  # ~25 Hz


@app.get("/")
async def root():
    index_file = STATIC_DIR / "index.html"
    if index_file.exists():
        return FileResponse(index_file)
    return {"status": "Radar Server Online", "static": "not found"}


@app.get("/api/ports")
async def list_ports():
    ports_list = []
    if HAS_SERIAL:
        for p in serial.tools.list_ports.comports():
            ports_list.append({
                "port": p.device,
                "description": p.description,
                "hwid": p.hwid
            })
    return {
        "ports": ports_list,
        "current": state.serial_port,
        "connected": state.is_connected,
        "simulating": state.simulation_mode
    }


@app.post("/api/connect")
async def connect_port(data: Dict[str, Any]):
    port = data.get("port")
    baudrate = int(data.get("baudrate", 115200))
    sim_mode = bool(data.get("simulation", False))

    if sim_mode:
        await disconnect_all()
        state.simulation_mode = True
        state.is_connected = True
        state.sim_task = asyncio.create_task(simulation_loop())
        await broadcast_message("status", {"connected": True, "simulation": True})
        return {"status": "ok", "mode": "simulation"}

    if not HAS_SERIAL:
        raise HTTPException(status_code=500, detail="PySerial no instalado")

    if not port:
        raise HTTPException(status_code=400, detail="Puerto no especificado")

    await disconnect_all()

    try:
        state.serial_conn = serial.Serial(port, baudrate, timeout=1)
        state.serial_port = port
        state.baudrate = baudrate
        state.is_connected = True
        state.simulation_mode = False
        time.sleep(1.2)
        try:
            state.serial_conn.write(b"D\n")
            time.sleep(0.1)
            state.serial_conn.write(b"S\n")
        except Exception:
            pass
        state.serial_task = asyncio.create_task(serial_reader_loop())
        await broadcast_message("status", {"connected": True, "simulation": False, "port": port})
        return {"status": "ok", "port": port, "baudrate": baudrate}
    except Exception as e:
        state.is_connected = False
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/api/disconnect")
async def disconnect_all():
    state.is_connected = False
    state.simulation_mode = False

    if state.serial_task:
        state.serial_task.cancel()
        state.serial_task = None

    if state.sim_task:
        state.sim_task.cancel()
        state.sim_task = None

    if state.serial_conn:
        try:
            state.serial_conn.close()
        except Exception:
            pass
        state.serial_conn = None
    state.serial_port = None
    await broadcast_message("status", {"connected": False, "simulation": False})
    return {"status": "ok", "connected": False}


@app.post("/api/command")
async def send_command(data: Dict[str, Any]):
    cmd = data.get("command", "")
    if not cmd:
        raise HTTPException(status_code=400, detail="Comando vacio")

    if state.simulation_mode:
        c = cmd.upper()
        if c == 'M':
            state.last_telemetry["mute"] = not state.last_telemetry.get("mute", False)
        elif c == 'C':
            state.last_telemetry["ref"] = state.last_telemetry.get("suelo", 35.0)
        elif c == 'R':
            state.last_telemetry["caida"] = False
        elif c == 'P':
            state.last_telemetry["_trigger_sweep"] = True
        elif c.startswith("YAW="):
            try:
                state.last_telemetry["yaw"] = float(c.split("=")[1])
            except ValueError:
                pass
        return {"status": "ok", "sim_executed": cmd}

    if state.is_connected and state.serial_conn and state.serial_conn.is_open:
        try:
            state.serial_conn.write(f"{cmd}\n".encode("ascii"))
            return {"status": "ok", "sent": cmd}
        except Exception as e:
            raise HTTPException(status_code=500, detail=f"Error enviando comando: {e}")
    else:
        raise HTTPException(status_code=400, detail="No conectado a puerto serie")


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    state.clients.add(websocket)
    
    # Enviar estado actual al cliente que recién se conecta
    await websocket.send_text(json.dumps({
        "type": "init",
        "data": {
            "connected": state.is_connected,
            "simulation": state.simulation_mode,
            "port": state.serial_port,
            "telemetry": state.last_telemetry
        }
    }))

    try:
        while True:
            raw_text = await websocket.receive_text()
            try:
                msg = json.loads(raw_text)
                action = msg.get("action")
                if action == "command":
                    cmd = msg.get("command", "")
                    await send_command({"command": cmd})
                elif action == "set_yaw":
                    state.last_telemetry["yaw"] = float(msg.get("yaw", 0.0))
                elif action == "set_sim_param":
                    key = msg.get("key")
                    val = msg.get("val")
                    if key in state.last_telemetry:
                        state.last_telemetry[key] = val
                elif action == "ping":
                    await websocket.send_text(json.dumps({"type": "pong"}))
            except json.JSONDecodeError:
                pass
    except WebSocketDisconnect:
        state.clients.discard(websocket)


# Montar carpeta estática
if STATIC_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")


def open_browser_delayed(url: str, delay: float = 1.2):
    def _open():
        time.sleep(delay)
        webbrowser.open(url)
    t = threading.Thread(target=_open, daemon=True)
    t.start()


def main():
    parser = argparse.ArgumentParser(description="Vision Beyond Sight - Servidor Asistivo")
    parser.add_argument("--port", type=int, default=8080, help="Puerto HTTP del servidor (default: 8080)")
    parser.add_argument("--host", default="0.0.0.0", help="Host de enlace (default: 0.0.0.0)")
    parser.add_argument("--puerto", help="Puerto serie inicial (ej: COM3)")
    parser.add_argument("--baudios", type=int, default=115200, help="Baudrate serie (default: 115200)")
    parser.add_argument("--sim", action="store_true", help="Iniciar en modo simulación de radar")
    parser.add_argument("--no-browser", action="store_true", help="No abrir automáticamente el navegador")
    args = parser.parse_args()

    if args.sim:
        state.simulation_mode = True
        state.is_connected = True

    local_url = f"http://localhost:{args.port}"
    print("==================================================")
    print("  VISION BEYOND SIGHT - TELEMETRIA & COBERTURA   ")
    print(f"  URL Local: {local_url}          ")
    print("==================================================")

    if not args.no_browser:
        open_browser_delayed(local_url, 1.2)

    @app.on_event("startup")
    async def startup_event():
        if args.sim:
            state.sim_task = asyncio.create_task(simulation_loop())
        elif args.puerto:
            try:
                await connect_port({"port": args.puerto, "baudrate": args.baudios})
            except Exception as e:
                print(f"[WARN] No se pudo conectar de inicio a {args.puerto}: {e}")

    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()

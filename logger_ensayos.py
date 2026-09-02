# -*- coding: utf-8 -*-
"""Logger de ensayos para Vision Beyond Sight v2.
Captura por USB (115200) las tramas EST y el flujo de depuracion DBG,
y los vuelca a dos CSV listos para analizar.

Uso:
    python logger_ensayos.py --puerto COM3 --baudios 115200 --duracion 300

Comandos que envia al inicio:
    D  -> imprime detalle de modos
    L  -> activa el flujo de alta tasa (DBG)

Si la trama no coincide con el formato, se ignora sin romper.
"""
import argparse
import csv
import re
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("Falta pyserial:  pip install pyserial")

EST_RE = re.compile(r"^EST\s+(.*)$")
DBG_RE = re.compile(r"^DBG\s+(.*)$")


def parse_kv(cadena):
    out = {}
    for tok in cadena.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", required=True, help="p. ej. COM3 o /dev/ttyUSB0")
    ap.add_argument("--baudios", type=int, default=115200)
    ap.add_argument("--duracion", type=float, default=300.0, help="segundos")
    ap.add_argument("--est", default="telemetria_est.csv")
    ap.add_argument("--dbg", default="depuracion_dbg.csv")
    args = ap.parse_args()

    cols_est = ["t", "modo", "frente", "suelo", "ref", "incl", "est",
                "caida", "riesgo", "desnivel", "dir", "ext", "mute"]
    cols_dbg = ["t", "micros", "modo", "front", "incl", "est",
                "alarma", "cross", "lat_pin"]

    ser = serial.Serial(args.puerto, args.baudios, timeout=1)
    time.sleep(2.0)
    ser.write(b"D\n")
    time.sleep(0.2)
    ser.write(b"L\n")

    t0 = time.time()
    with open(args.est, "w", newline="", encoding="utf-8") as fest, \
         open(args.dbg, "w", newline="", encoding="utf-8") as fdbg:
        west = csv.DictWriter(fest, fieldnames=cols_est)
        wdbg = csv.DictWriter(fdbg, fieldnames=cols_dbg)
        west.writeheader()
        wdbg.writeheader()
        print(f"Registrando {args.duracion}s desde {args.puerto} ...")
        while time.time() - t0 < args.duracion:
            if not ser.in_waiting:
                time.sleep(0.005)
                continue
            linea = ser.readline().decode("ascii", errors="ignore").strip()
            if not linea:
                continue
            t = round(time.time() - t0, 4)
            m = EST_RE.match(linea)
            if m:
                kv = parse_kv(m.group(1))
                row = {"t": t}
                for c in cols_est[1:]:
                    row[c] = kv.get(c, "")
                west.writerow(row)
                continue
            m = DBG_RE.match(linea)
            if m:
                kv = parse_kv(m.group(1))
                row = {"t": t}
                for c in cols_dbg[1:]:
                    row[c] = kv.get(c, "")
                wdbg.writerow(row)
                continue
        ser.write(b"L\n")
    print("OK ->", args.est, "|", args.dbg)


if __name__ == "__main__":
    main()

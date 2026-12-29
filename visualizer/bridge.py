#!/usr/bin/env python3
"""
Bridge between the ESP32 and the browser.

Reads orientation JSON lines from the ESP32 over USB serial and republishes
them on a local WebSocket (ws://localhost:8765) for the browser page. Also
serves the visualizer page itself over plain HTTP (http://localhost:8080).
No WiFi/network involved beyond localhost.
"""
import asyncio
import glob
import http.server
import json
import os
import sys
import threading
import time
from pathlib import Path

import serial
import websockets

# The port is discovered, not hardcoded. macOS renames the device on replug
# (/dev/cu.usbserial-110 became /dev/cu.usbserial-10 after one unplug), and a
# stale name here looks exactly like a dead board: the page serves fine, the
# WebSocket connects, and no data ever arrives. Set MUSIGLOVE_PORT to override.
SERIAL_PORT_ENV = "MUSIGLOVE_PORT"
PORT_GLOBS = ["/dev/cu.usbserial*", "/dev/cu.wchusbserial*",
              "/dev/cu.SLAB_USBtoUART*", "/dev/cu.usbmodem*"]
SERIAL_BAUD = 460800


def find_port():
    """Return the ESP32's serial device, or None if it isn't plugged in."""
    override = os.environ.get(SERIAL_PORT_ENV)
    if override:
        return override
    found = []
    for pattern in PORT_GLOBS:
        found.extend(sorted(glob.glob(pattern)))
    return found[0] if found else None
WS_PORT = 8765
HTTP_PORT = 8080
RECONNECT_DELAY_S = 1.0
HTML_FILE = Path(__file__).parent / "arm.html"

clients = set()
main_loop = None


def open_serial(port):
    ser = serial.Serial(port, SERIAL_BAUD, timeout=1)
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False
    return ser


def serial_reader_thread():
    # Auto-reconnects if the USB cable is unplugged/replugged mid-session —
    # otherwise a yanked cable kills this thread silently while the
    # WebSocket relay stays up, showing "connected" but frozen with no data.
    while True:
        port = find_port()
        if port is None:
            # Say so plainly and keep waiting. Silence here is indistinguishable
            # from a hung sensor when you are staring at the browser.
            print("[bridge] no ESP32 serial device found (looked for "
                  + ", ".join(PORT_GLOBS) + ") — plug it in; retrying...",
                  file=sys.stderr)
            time.sleep(RECONNECT_DELAY_S)
            continue
        try:
            ser = open_serial(port)
            print(f"[bridge] reading serial from {port} @ {SERIAL_BAUD}", file=sys.stderr)
            while True:
                line = ser.readline().decode(errors="replace").strip()
                if not line or not line.startswith("{"):
                    if line:
                        print(f"[esp32] {line}", file=sys.stderr)
                    continue
                try:
                    json.loads(line)  # validate
                except ValueError:
                    continue
                if main_loop is not None:
                    asyncio.run_coroutine_threadsafe(broadcast(line), main_loop)
        except (serial.SerialException, OSError) as e:
            print(f"[bridge] serial error on {port} ({e}); rescanning in "
                  f"{RECONNECT_DELAY_S}s...", file=sys.stderr)
            time.sleep(RECONNECT_DELAY_S)


async def broadcast(message):
    dead = set()
    for ws in clients:
        try:
            await ws.send(message)
        except Exception:
            dead.add(ws)
    clients.difference_update(dead)


async def ws_handler(websocket):
    clients.add(websocket)
    print(f"[bridge] browser client connected ({len(clients)} total)", file=sys.stderr)
    try:
        async for _ in websocket:
            pass
    finally:
        clients.discard(websocket)
        print(f"[bridge] browser client disconnected ({len(clients)} total)", file=sys.stderr)


class StaticHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(HTML_FILE.parent), **kwargs)

    def do_GET(self):
        if self.path == "/":
            self.path = "/" + HTML_FILE.name
        return super().do_GET()

    def log_message(self, fmt, *args):
        pass


def http_server_thread():
    srv = http.server.ThreadingHTTPServer(("localhost", HTTP_PORT), StaticHandler)
    print(f"[bridge] serving {HTML_FILE.name} at http://localhost:{HTTP_PORT}/", file=sys.stderr)
    srv.serve_forever()


async def main():
    global main_loop
    main_loop = asyncio.get_running_loop()

    threading.Thread(target=serial_reader_thread, daemon=True).start()
    threading.Thread(target=http_server_thread, daemon=True).start()

    async with websockets.serve(ws_handler, "localhost", WS_PORT):
        print(f"[bridge] WebSocket relay at ws://localhost:{WS_PORT}/", file=sys.stderr)
        print(f"[bridge] open http://localhost:{HTTP_PORT}/ in a browser", file=sys.stderr)
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())

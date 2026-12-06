"""FlightOS extension: XD series serial winch bridge for Nexus.

Runs winch_bridge.Bridge (the same bridge as nexus_winch_bridge.py in the Nexus repo) against the winch's serial
port and a MAVLink endpoint it registers with the FlightOS autopilot router, and serves a small status and
settings page.
"""

import glob
import json
import os
import threading
import time
import urllib.request
from argparse import Namespace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional

import winch_bridge

DATA_DIR = Path(os.environ.get("WINCH_DATA_DIR", "/data"))
WEB_PORT = int(os.environ.get("WINCH_WEB_PORT", "8082"))
VERSION = os.environ.get("WINCH_EXTENSION_VERSION", "dev")
SETTINGS_FILE = DATA_DIR / "settings.json"
STATIC_DIR = Path(__file__).resolve().parent / "static"
ENDPOINTS_URL = "http://127.0.0.1/ardupilot-manager/v1.0/endpoints/"
ENDPOINT_NAME = "Nexus Winch"

DEFAULT_SETTINGS: Dict[str, Any] = {
    # Empty picks the first USB serial adapter found
    "serial_device": "",
    "mavlink_port": 14573,
    "failsafe_action": 1,       # link loss during a manual move: 0 nothing, 1 stop, 2 raise fully
    "failsafe_timeout": 5.0,
    "telemetry_hz": 5,
    "rf_orientation": 25,       # downward rangefinder
}

WINCH_STATUS = {
    0: "Holding", 1: "Rope cut", 2: "Fully raised", 3: "Touched down", 4: "Raising", 5: "Lowering",
    8: "Too light to lower", 9: "Rope fully out", 10: "Overcurrent while holding", 11: "Overcurrent while raising",
    12: "Rope twisted", 13: "Motor failure stop",
}
SEQUENCE_STATE = {0: "Idle", 1: "Lowering fast", 2: "Lowering to touchdown", 3: "Touched down", 4: "Raising",
                  5: "Delivery complete", 9: "Failed"}


def serial_devices() -> List[str]:
    """Stable USB names first, then the Pi's own UARTs."""
    devices = sorted(glob.glob("/dev/serial/by-id/*"))
    devices += sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
    devices += sorted(glob.glob("/dev/ttyAMA*")) + sorted(glob.glob("/dev/serial[0-9]"))
    return devices


def load_settings() -> Dict[str, Any]:
    settings = dict(DEFAULT_SETTINGS)
    try:
        settings.update(json.loads(SETTINGS_FILE.read_text()))
    except (OSError, ValueError):
        pass
    return settings


def register_mavlink_endpoint(port: int) -> str:
    try:
        with urllib.request.urlopen(ENDPOINTS_URL, timeout=10) as response:
            endpoints = json.load(response)
        existing = next((endpoint for endpoint in endpoints if endpoint["name"] == ENDPOINT_NAME), None)
        wanted = {
            "name": ENDPOINT_NAME,
            "owner": "wingxtra.winch",
            "connection_type": "udpout",
            "place": "127.0.0.1",
            "argument": port,
            "persistent": True,
            "protected": False,
            "enabled": True,
            "overwrite_settings": False,
        }
        if existing is not None:
            if all(existing.get(key) == wanted[key] for key in ("connection_type", "place", "argument", "enabled")):
                return "ok"
            method = "PUT"
        else:
            method = "POST"
        request = urllib.request.Request(
            ENDPOINTS_URL,
            data=json.dumps([wanted]).encode(),
            headers={"Content-Type": "application/json"},
            method=method,
        )
        with urllib.request.urlopen(request, timeout=10):
            return "ok"
    except Exception as error:  # pylint: disable=broad-except
        return f"failed: {error}"


class App:
    def __init__(self) -> None:
        self.settings = load_settings()
        self.bridge: Optional[winch_bridge.Bridge] = None
        self.device = ""
        self.error = ""
        self.endpoint = "not registered"

    def _bridge_args(self, device: str) -> Namespace:
        s = self.settings
        return Namespace(
            serial=device,
            mavlink=f"udpin:127.0.0.1:{int(s['mavlink_port'])}",
            failsafe_action=int(s["failsafe_action"]),
            failsafe_timeout=float(s["failsafe_timeout"]),
            telemetry_hz=int(s["telemetry_hz"]),
            rf_orientation=int(s["rf_orientation"]),
        )

    def run_bridge(self) -> None:
        # Keep trying: the winch adapter may be plugged in after boot, or unplugged in flight and back
        while True:
            # Never guess: the first USB serial device is often the flight controller itself
            device = self.settings["serial_device"]
            if not device:
                self.error = "No winch serial port selected. Pick it in the settings below."
                time.sleep(3)
                continue
            try:
                self.device = device
                self.bridge = winch_bridge.Bridge(self._bridge_args(device))
                self.error = ""
                self.bridge.run()
            except Exception as error:  # pylint: disable=broad-except
                self.error = f"{device}: {error}"
                print(f"Bridge stopped: {self.error}", flush=True)
                try:
                    if self.bridge is not None:
                        self.bridge.port.close()
                        self.bridge.mav.close()     # frees the UDP port for the next attempt
                except Exception:  # pylint: disable=broad-except
                    pass
                self.bridge = None
                time.sleep(3)

    def status(self) -> Dict[str, Any]:
        b = self.bridge
        now = winch_bridge.now_ms()
        winch_ok = b is not None and now - b.winch_last < 2000
        return {
            "version": VERSION,
            "serial_device": self.device,
            "serial_devices": serial_devices(),
            "error": self.error,
            "mavlink_endpoint": self.endpoint,
            "vehicle_sysid": b.vehicle_sysid if b else None,
            "nexus_connected": b is not None and b.gcs_sysid is not None and now - b.last_keepalive < 3000,
            "winch_connected": winch_ok,
            "winch_status": WINCH_STATUS.get(b.winch_status, f"Status {b.winch_status}") if winch_ok else "No data",
            "rope_length": round(b.rope_len, 2) if b else 0,
            "rangefinder": round(b.rf_distance, 2) if b is not None and b.rangefinder_ok() else None,
            "sequence": SEQUENCE_STATE.get(b.seq, str(b.seq)) if b else "Idle",
            "settings": self.settings,
        }

    def save_settings(self, body: Dict[str, Any]) -> None:
        settings = dict(self.settings)
        for key, cast in (("serial_device", str), ("failsafe_action", int), ("failsafe_timeout", float),
                          ("telemetry_hz", int), ("rf_orientation", int)):
            if key in body:
                settings[key] = cast(body[key])
        if settings["failsafe_action"] not in (0, 1, 2):
            raise ValueError("failsafe_action must be 0, 1 or 2")
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        SETTINGS_FILE.write_text(json.dumps(settings, indent=2))
        # Settings are read at start; exit and let Docker's restart policy bring us back with them
        threading.Timer(0.5, lambda: os._exit(0)).start()  # pylint: disable=protected-access

    def start(self) -> None:
        self.endpoint = register_mavlink_endpoint(int(self.settings["mavlink_port"]))
        threading.Thread(target=self.run_bridge, daemon=True).start()


APP: App


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args: Any) -> None:
        pass

    def _send(self, code: int, body: bytes, content_type: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, data: Any, code: int = 200) -> None:
        self._send(code, json.dumps(data).encode())

    def do_GET(self) -> None:  # pylint: disable=invalid-name
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self._send(200, (STATIC_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif path == "/health":
            self._json({"ok": True})
        elif path == "/status":
            self._json(APP.status())
        elif path == "/register_service":
            self._json(
                {
                    "name": "Nexus Winch",
                    "description": "Serial control of the XD winch for Nexus: telemetry, exact lowering, rangefinder delivery",
                    "icon": "mdi-arrow-collapse-down",
                    "company": "Wingxtra Aerospace",
                    "version": VERSION,
                    "webpage": "https://github.com/Wingxtra-Aerospace/flightos-winch",
                    "api": "",
                }
            )
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self) -> None:  # pylint: disable=invalid-name
        path = self.path.split("?")[0]
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if path == "/settings":
                APP.save_settings(body)
            else:
                self._json({"error": "not found"}, 404)
                return
            self._json({"ok": True})
        except (KeyError, ValueError, TypeError) as error:
            self._json({"error": str(error)}, 400)


def main() -> None:
    global APP  # pylint: disable=global-statement
    APP = App()
    APP.start()
    print(f"Nexus winch extension {VERSION} on port {WEB_PORT}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", WEB_PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()

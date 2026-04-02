from __future__ import annotations

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict

from pymavlink import mavutil


HOST = "127.0.0.1"
PORT = 8765
DRONE_MAP_CONFIGS = (
    {"name": "drone1", "default_port": 14551, "color": "#ff6b6b"},
    {"name": "drone2", "default_port": 14561, "color": "#4dabf7"},
    {"name": "drone3", "default_port": 14571, "color": "#ffd43b"},
    {"name": "drone4", "default_port": 14581, "color": "#69db7c"},
    {"name": "drone5", "default_port": 14591, "color": "#f783ac"},
    {"name": "drone6", "default_port": 14601, "color": "#9775fa"},
)
MISSION_FEED_EVENTS = {
    "scan_move",
    "person_detected",
    "response_assignment",
    "response_launch",
    "response_arrival",
    "backup_retask",
}

state_lock = threading.Lock()
drone_state: Dict[str, Dict[str, Any]] = {}
event_log_path = Path("mission_events.jsonl")
event_log_start_line = 0


HTML_PAGE = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Six Drone Live Map</title>
  <link
    rel="stylesheet"
    href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"
    integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY="
    crossorigin=""
  >
  <style>
    html, body {
      margin: 0;
      height: 100%;
      font-family: Arial, sans-serif;
      background: #101418;
      color: #f3f5f7;
    }
    #map {
      height: 100%;
      width: 100%;
    }
    .panel {
      position: absolute;
      top: 12px;
      z-index: 1000;
      background: rgba(16, 20, 24, 0.92);
      border: 1px solid rgba(255, 255, 255, 0.16);
      border-radius: 12px;
      padding: 12px 14px;
      box-shadow: 0 10px 24px rgba(0, 0, 0, 0.28);
      backdrop-filter: blur(6px);
    }
    .status-panel {
      left: 12px;
      min-width: 320px;
      max-width: 360px;
    }
    .mission-panel {
      right: 12px;
      min-width: 300px;
      max-width: 340px;
    }
    .title {
      margin: 0 0 8px;
      font-size: 18px;
      font-weight: 700;
    }
    .subtitle {
      margin: 0 0 10px;
      font-size: 13px;
      color: #b7c0c8;
    }
    .drone {
      margin-top: 10px;
      padding-top: 10px;
      border-top: 1px solid rgba(255, 255, 255, 0.08);
      font-size: 13px;
      line-height: 1.5;
    }
    .name {
      font-weight: 700;
    }
    .dot {
      display: inline-block;
      width: 10px;
      height: 10px;
      border-radius: 50%;
      margin-right: 8px;
    }
    .drone-marker {
      position: relative;
      width: 34px;
      height: 34px;
      transform: translate(-50%, -50%);
      filter: drop-shadow(0 6px 8px rgba(0, 0, 0, 0.32));
    }
    .drone-body {
      position: absolute;
      left: 50%;
      top: 50%;
      width: 14px;
      height: 18px;
      transform: translate(-50%, -50%);
      border-radius: 7px 7px 10px 10px;
      border: 2px solid rgba(255, 255, 255, 0.88);
      background: var(--drone-color);
    }
    .drone-body::after {
      content: "";
      position: absolute;
      left: 50%;
      top: -5px;
      width: 0;
      height: 0;
      transform: translateX(-50%);
      border-left: 5px solid transparent;
      border-right: 5px solid transparent;
      border-bottom: 7px solid rgba(255, 255, 255, 0.95);
    }
    .drone-arm {
      position: absolute;
      left: 50%;
      top: 50%;
      width: 22px;
      height: 3px;
      border-radius: 999px;
      background: rgba(255, 255, 255, 0.85);
      transform-origin: center;
    }
    .drone-arm-a {
      transform: translate(-50%, -50%) rotate(45deg);
    }
    .drone-arm-b {
      transform: translate(-50%, -50%) rotate(-45deg);
    }
    .drone-rotor {
      position: absolute;
      width: 8px;
      height: 8px;
      border-radius: 50%;
      border: 2px solid rgba(255, 255, 255, 0.95);
      background: rgba(16, 20, 24, 0.75);
      box-shadow: 0 0 0 2px rgba(255, 255, 255, 0.18);
    }
    .drone-rotor-1 { left: 3px; top: 3px; }
    .drone-rotor-2 { right: 3px; top: 3px; }
    .drone-rotor-3 { left: 3px; bottom: 3px; }
    .drone-rotor-4 { right: 3px; bottom: 3px; }
    .connected { color: #77d970; }
    .error { color: #ff8a80; }
    .feed {
      margin-top: 12px;
      padding-top: 10px;
      border-top: 1px solid rgba(255, 255, 255, 0.08);
    }
    .feed-title {
      margin: 0 0 8px;
      font-size: 13px;
      font-weight: 700;
      color: #b7c0c8;
    }
    .feed-box {
      overflow-y: auto;
      padding-right: 4px;
      font-size: 12px;
      line-height: 1.45;
      scrollbar-gutter: stable;
    }
    .raw-feed {
      max-height: 120px;
    }
    .mission-feed {
      max-height: 360px;
    }
    .event-entry {
      margin-bottom: 8px;
      padding: 8px;
      border-radius: 8px;
      background: rgba(255, 255, 255, 0.05);
    }
    .mission-entry {
      margin-bottom: 8px;
      padding: 10px;
      border-radius: 10px;
      background: rgba(255, 255, 255, 0.06);
      border: 1px solid rgba(255, 255, 255, 0.08);
    }
    .event-time {
      color: #8eb6ff;
      font-size: 11px;
      margin-bottom: 2px;
    }
    .mission-text {
      font-size: 13px;
      color: #f6f7fb;
    }
    @media (max-width: 900px) {
      .mission-panel {
        top: auto;
        bottom: 12px;
        right: 12px;
        left: 12px;
        max-width: none;
        min-width: 0;
      }
      .status-panel {
        max-width: 360px;
      }
      .mission-feed {
        max-height: 180px;
      }
    }
  </style>
</head>
<body>
  <div class="panel status-panel">
    <p class="title">Six Drone Live Map</p>
    <p class="subtitle">Live positions for the scout and backup drones</p>
    <div id="status"></div>
    <div class="feed">
      <p class="feed-title">Raw Event Log</p>
      <div id="events" class="feed-box raw-feed"></div>
    </div>
  </div>
  <div class="panel mission-panel">
    <p class="title">Mission Feed</p>
    <p class="subtitle">Where drones are going and where people are detected</p>
    <div id="mission-feed" class="feed-box mission-feed"></div>
  </div>
  <div id="map"></div>

  <script
    src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"
    integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo="
    crossorigin=""
  ></script>
  <script>
    const map = L.map('map').setView([35.145300, 33.410900], 17);
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 20,
      attribution: '&copy; OpenStreetMap contributors'
    }).addTo(map);

    const markers = {};
    let autoFitDone = false;

    function markerIcon(color) {
      return L.divIcon({
        className: '',
        html: `
          <div class="drone-marker" style="--drone-color:${color}">
            <div class="drone-arm drone-arm-a"></div>
            <div class="drone-arm drone-arm-b"></div>
            <div class="drone-rotor drone-rotor-1"></div>
            <div class="drone-rotor drone-rotor-2"></div>
            <div class="drone-rotor drone-rotor-3"></div>
            <div class="drone-rotor drone-rotor-4"></div>
            <div class="drone-body"></div>
          </div>`,
        iconSize: [34, 34],
        iconAnchor: [17, 17],
      });
    }

    function updateStatus(drones) {
      const status = document.getElementById('status');
      status.innerHTML = drones.map((drone) => {
        const connected = drone.connected && drone.lat !== null && drone.lon !== null;
        const details = connected
          ? `sysid=${drone.sysid} | lat=${drone.lat.toFixed(6)} | lon=${drone.lon.toFixed(6)} | alt=${drone.alt.toFixed(1)} m`
          : (drone.error || 'waiting for data...');
        return `
          <div class="drone">
            <div class="name">
              <span class="dot" style="background:${drone.color}"></span>${drone.name}
            </div>
            <div class="${connected ? 'connected' : 'error'}">${details}</div>
          </div>
        `;
      }).join('');
    }

    function updateMarkers(drones) {
      const points = [];
      drones.forEach((drone) => {
        if (drone.lat === null || drone.lon === null) {
          return;
        }

        points.push([drone.lat, drone.lon]);
        if (!markers[drone.name]) {
          markers[drone.name] = L.marker([drone.lat, drone.lon], {
            icon: markerIcon(drone.color)
          }).addTo(map);
          markers[drone.name].bindPopup(drone.name);
        } else {
          markers[drone.name].setLatLng([drone.lat, drone.lon]);
        }

        markers[drone.name].setPopupContent(
          `${drone.name}<br>sysid=${drone.sysid}<br>alt=${drone.alt.toFixed(1)} m`
        );
      });

      if (points.length >= 2) {
        const bounds = L.latLngBounds(points);
        if (!autoFitDone) {
          map.fitBounds(bounds.pad(0.35));
          autoFitDone = true;
        }
      }
    }

    function shouldStickToBottom(element, threshold = 24) {
      return element.scrollHeight - element.scrollTop - element.clientHeight < threshold;
    }

    function renderFeed(elementId, entries, entryClass) {
      const element = document.getElementById(elementId);
      const keepAtBottom = shouldStickToBottom(element);
      element.innerHTML = entries.join('');
      if (keepAtBottom) {
        element.scrollTop = element.scrollHeight;
      }
    }

    function updateEvents(events) {
      const entries = events.map((event) => `
        <div class="event-entry">
          <div class="event-time">${event.timestamp}</div>
          <div>${event.message}</div>
        </div>
      `);
      renderFeed('events', entries, 'event-entry');
    }

    function buildMissionEntries(events) {
      return events
        .filter((event) => [
          'scan_move',
          'person_detected',
          'response_assignment',
          'response_launch',
          'response_arrival',
          'backup_retask'
        ].includes(event.event))
        .slice(-18)
        .map((event) => `
          <div class="mission-entry">
            <div class="event-time">${event.timestamp}</div>
            <div class="mission-text">${event.message}</div>
          </div>
        `);
    }

    function updateMissionFeed(events) {
      renderFeed('mission-feed', buildMissionEntries(events), 'mission-entry');
    }

    async function refresh() {
      const response = await fetch('/positions');
      const data = await response.json();
      updateStatus(data.drones);
      updateMarkers(data.drones);
      updateEvents(data.events || []);
      updateMissionFeed(data.events || []);
    }

    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>
"""


def update_drone_state(name: str, **kwargs: Any) -> None:
    with state_lock:
        drone_state[name].update(kwargs)


def track_drone(name: str, endpoint: str) -> None:
    while True:
        try:
            update_drone_state(name, connected=False, error=None)
            link = mavutil.mavlink_connection(endpoint, source_system=250)
            heartbeat = link.wait_heartbeat(timeout=30)
            update_drone_state(
                name,
                connected=True,
                sysid=heartbeat.get_srcSystem(),
                error=None,
            )

            while True:
                message = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
                if message is None:
                    continue

                update_drone_state(
                    name,
                    connected=True,
                    lat=message.lat / 1e7,
                    lon=message.lon / 1e7,
                    alt=message.relative_alt / 1000.0,
                    error=None,
                )
        except Exception as exc:  # pragma: no cover - defensive loop for live usage
            update_drone_state(name, connected=False, error=str(exc))


class MapRequestHandler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:  # noqa: N802
        if self.path == "/":
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path == "/positions":
            with state_lock:
                body = json.dumps(
                    {
                        "drones": list(drone_state.values()),
                        "events": load_recent_events(event_log_path),
                    }
                ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(404)
        self.end_headers()

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A003
        return


def load_recent_events(path: Path, max_events: int = 24) -> list[dict[str, Any]]:
    if not path.exists():
        return []

    lines = path.read_text(encoding="utf-8").splitlines()
    recent_lines = lines[event_log_start_line:]
    events: list[dict[str, Any]] = []
    for line in recent_lines[-max_events:]:
        if not line.strip():
            continue
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return events


def main() -> None:
    global event_log_path, event_log_start_line

    parser = argparse.ArgumentParser(description="Show six drones on one live browser map")
    for config in DRONE_MAP_CONFIGS:
        parser.add_argument(
            f"--{config['name']}-port",
            type=int,
            default=config["default_port"],
            help=f"UDP port for {config['name']} map feed",
        )
    parser.add_argument("--host", default=HOST, help="HTTP host for the map server")
    parser.add_argument("--port", type=int, default=PORT, help="HTTP port for the map server")
    parser.add_argument("--event-log", default=str(event_log_path), help="Mission event JSONL path")
    args = parser.parse_args()

    drones = {}
    for config in DRONE_MAP_CONFIGS:
        port = getattr(args, f"{config['name']}_port")
        drones[config["name"]] = {
            "endpoint": f"udp:127.0.0.1:{port}",
            "color": config["color"],
        }

    with state_lock:
        drone_state.clear()
        for name, config in drones.items():
            drone_state[name] = {
                "name": name,
                "endpoint": config["endpoint"],
                "color": config["color"],
                "connected": False,
                "sysid": None,
                "lat": None,
                "lon": None,
                "alt": None,
                "error": None,
            }

    event_log_path = Path(args.event_log)
    if event_log_path.exists():
        event_log_start_line = len(event_log_path.read_text(encoding="utf-8").splitlines())
    else:
        event_log_start_line = 0

    for name, config in drones.items():
        thread = threading.Thread(
            target=track_drone,
            args=(name, config["endpoint"]),
            daemon=True,
        )
        thread.start()

    server = ThreadingHTTPServer((args.host, args.port), MapRequestHandler)
    print(f"Live map server running on http://{args.host}:{args.port}")
    for name, config in drones.items():
        print(f"{name} map feed: {config['endpoint']}")
    print("Open that address in your browser to see all six drones on one map.")
    server.serve_forever()


if __name__ == "__main__":
    main()
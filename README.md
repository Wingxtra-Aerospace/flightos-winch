# Nexus Winch (FlightOS extension)

Connects the XD series winch's serial port (115200 8N1) to Nexus over MAVLink, so Nexus gets live winch data
and exact control on top of PWM. It is the companion computer version of the Nexus winch bridge; the flight
controller version is `tools/NexusWinch/nexus_winch.lua` in the Nexus repo. Use one or the other: the winch has
one serial port.

What runs here, on the aircraft:

- Relays winch frames between the serial port and Nexus (MAVLink `TUNNEL`, payload types `0xA710`/`0xA711`).
- **Rangefinder delivery**: lowers fast to `rangefinder height - hook offset - margin`, then lowers until
  touchdown, waits for the hook to release and raises. Started from Nexus; finishes even if the link drops.
- **Link loss failsafe** for manual moves (stop, raise, or nothing).
- Winch faults as STATUSTEXT messages.

## Install

1. Wire the winch serial port to a USB serial adapter on the Pi (or to the Pi's UART).
2. Install the extension: FlightOS → Extensions → Installed → **+**
   - Identifier: `wingxtra.winch`
   - Name: `Nexus Winch`
   - Docker image: `ghcr.io/wingxtra-aerospace/flightos-winch`, tag: the release version (e.g. `0.1.0`)
   - Permissions: the `permissions` label in the `Dockerfile`
3. Open the extension page (port 8082), pick the winch serial port and save. Nothing is opened until you do, so the bridge can never grab the flight controller's USB port.
4. The extension adds a **Nexus Winch** MAVLink endpoint (UDP 14573) to the autopilot router by itself.
5. In Nexus, the Winch button shows the serial winch controls once the status page says Nexus is connected.

The rangefinder must be a downward `DISTANCE_SENSOR` from the autopilot (orientation 25 by default).

## Settings (extension page)

| Setting | Default | |
|---|---|---|
| Winch serial port | none (must be picked) | `/dev/serial/by-id/...` names stay the same across reboots |
| If Nexus is lost during a manual move | Stop the winch | or raise fully, or do nothing |
| Seconds without Nexus before acting | 5 | |
| Telemetry to Nexus | 5 per second | the winch sends 10 |
| Rangefinder orientation | 25 (down) | |

Saving restarts the extension with the new settings.

## Release

Push a `v*` tag: the workflow tests, builds amd64 and arm64 images, and publishes
`ghcr.io/wingxtra-aerospace/flightos-winch:<version>`.

## Development

```
pip install pymavlink==2.4.50 pyserial==3.5
python -m unittest discover -s tests -v
```

`app/winch_bridge.py` is a copy of `tools/NexusWinch/nexus_winch_bridge.py` from the Nexus repo; keep them the same.

## To confirm on the real winch

- Whether "lower/raise by length" moves *by* the length or *to* it (the bridge assumes *by*).
- Units of rope speed and swing values (not given in the manual).

# syntax=docker/dockerfile:1
FROM debian:bookworm-slim
RUN apt-get update     && apt-get install -y --no-install-recommends python3 python3-pip     && pip3 install --no-cache-dir --break-system-packages pymavlink==2.4.50 pyserial==3.5     && rm -rf /var/lib/apt/lists/*
COPY app/ /opt/flightos-winch/
ENV WINCH_DATA_DIR=/data WINCH_WEB_PORT=8081 PYTHONUNBUFFERED=1 MAVLINK20=1

ARG VERSION=0.0.0
ENV WINCH_EXTENSION_VERSION=${VERSION}
# Serial access like the precision landing extension: /dev bound in, character devices limited to serial ports
# (4 ttyS/ttyAMA0 on some kernels, 166 ttyACM, 188 ttyUSB, 204 ttyAMA)
LABEL version="${VERSION}" \
      type="device-integration" \
      tags='["winch","payload","delivery"]' \
      authors='[{"name":"Wingxtra Aerospace Ltd.","email":"hello@wingxtra.com"}]' \
      company='{"name":"Wingxtra Aerospace Ltd.","about":"Serial winch control for Nexus","email":"hello@wingxtra.com"}' \
      readme="https://raw.githubusercontent.com/Wingxtra-Aerospace/flightos-winch/main/README.md" \
      links='{"github":"https://github.com/Wingxtra-Aerospace/flightos-winch"}' \
      org.opencontainers.image.title="Nexus Winch" \
      org.opencontainers.image.description="Bridges the XD series winch serial port to Nexus over MAVLink, with rangefinder delivery and link loss failsafe" \
      org.opencontainers.image.source="https://github.com/Wingxtra-Aerospace/flightos-winch" \
      permissions='{"ExposedPorts":{"8081/tcp":{}},"HostConfig":{"NetworkMode":"host","Binds":["/usr/blueos/extensions/winch:/data","/dev:/dev","/run/udev:/run/udev:ro"],"DeviceCgroupRules":["c 4:* rmw","c 166:* rmw","c 188:* rmw","c 204:* rmw"],"RestartPolicy":{"Name":"unless-stopped"},"CapDrop":["ALL"],"SecurityOpt":["no-new-privileges:true"],"Memory":268435456,"PidsLimit":64}}'
EXPOSE 8081
HEALTHCHECK --interval=15s --timeout=3s --start-period=10s --retries=3 \
    CMD python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8081/health', timeout=2)" || exit 1
CMD ["python3", "/opt/flightos-winch/main.py"]

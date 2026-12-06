#!/usr/bin/env python3
"""
nexus_winch_bridge.py - Nexus serial winch bridge for a companion computer.

Same job and same Nexus protocol as nexus_winch.lua, for when the winch serial port is plugged
into the companion computer instead of the flight controller.

  winch serial  <->  this script  <->  MAVLink (mavlink-router / flight controller)  <->  Nexus

Needs:   pip install pymavlink pyserial
Example: python3 nexus_winch_bridge.py --serial /dev/ttyUSB0 --mavlink udpout:127.0.0.1:14560

The MAVLink endpoint must reach both the flight controller (for its system id and rangefinder)
and Nexus (for the TUNNEL messages). With mavlink-router, add a UDP endpoint for this script.
"""

import argparse
import os
import struct
import sys
import time

os.environ.setdefault("MAVLINK20", "1")     # TUNNEL is a MAVLink 2 message; must be set before importing pymavlink

import serial
from pymavlink import mavutil

VERSION = 1
PT_RAW = 0xA710
PT_CTRL = 0xA711

REG_STOP = 10101
REG_LOWER_BOTTOM = 10102
REG_RAISE_FULL = 10104
REG_COMM_MODE = 10109
REG_RAISE_LEN = 10113
REG_LOWER_LEN = 10114

ST_HOLD, ST_CUT, ST_TOP, ST_BOTTOM, ST_RAISING, ST_LOWERING = 0, 1, 2, 3, 4, 5
ST_TOO_LIGHT, ST_ROPE_OUT = 8, 9

SEQ_IDLE, SEQ_FAST, SEQ_GROUND, SEQ_TOUCHED, SEQ_RAISING, SEQ_DONE, SEQ_FAILED = 0, 1, 2, 3, 4, 5, 9

SEV_CRITICAL, SEV_WARNING, SEV_INFO = 2, 4, 6


def now_ms():
    return int(time.monotonic() * 1000)


# --------------------------------------------------------------------------- winch protocol
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def stuff(frame: bytes) -> bytes:
    return frame[:1] + frame[1:].replace(b"\xEB", b"\xEB\x00")


def finalize(body: bytes) -> bytes:
    return stuff(body + struct.pack(">H", crc16(body)))  # CRC high byte first


def cmd_byte(reg: int, value: int) -> bytes:
    return finalize(struct.pack(">BBHB", 0xEB, 0x01, reg, value))


def cmd_len(reg: int, meters: float) -> bytes:
    cm = max(0, min(32767, int(round(meters * 100))))
    return finalize(struct.pack(">BBHH", 0xEB, 0x01, reg, cm))


class FrameParser:
    """Unstuffs the byte stream and returns complete CRC-valid frames (unstuffed, CRC included)."""

    def __init__(self):
        self.frame = None
        self.pending_header = False

    @staticmethod
    def _expected(f):
        if len(f) < 2:
            return -1
        fc = f[1]
        if fc == 0x01:
            if len(f) < 5:
                return -1
            reg = (f[3] << 8) | f[4]
            return 9 if reg in (REG_RAISE_LEN, REG_LOWER_LEN) else 8
        if fc == 0x03:
            return -1 if len(f) < 7 else 7 + f[6] + 2
        if fc == 0x10:
            return 8
        return 0

    def _add(self, b, out):
        self.frame.append(b)
        exp = self._expected(self.frame)
        if exp == 0 or len(self.frame) > 200:
            self.frame = None
            return
        if exp < 0 or len(self.frame) < exp:
            return
        f = bytes(self.frame)
        self.frame = None
        if crc16(f[:exp - 2]) == ((f[exp - 2] << 8) | f[exp - 1]):
            out.append(f)

    def push(self, data: bytes):
        out = []
        for b in data:
            if self.pending_header:
                self.pending_header = False
                if b == 0x00:
                    if self.frame is not None:
                        self._add(0xEB, out)
                    continue
                self.frame = bytearray([0xEB])
            if b == 0xEB:
                self.pending_header = True
            elif self.frame is not None:
                self._add(b, out)
        return out


# --------------------------------------------------------------------------- bridge
class Bridge:
    def __init__(self, args):
        self.args = args
        self.port = serial.Serial(args.serial, 115200, timeout=0)
        self.mav = mavutil.mavlink_connection(args.mavlink, source_system=1, source_component=191)
        self.parser = FrameParser()

        self.vehicle_sysid = None
        self.winch_status = -1
        self.winch_last = 0
        self.rope_len = 0.0
        self.last_fault = -1

        self.gcs_sysid = None
        self.last_keepalive = 0
        self.failsafe_done = False

        self.rf_distance = None
        self.rf_last = 0

        self.last_tlm_fwd = 0
        self.tlm_hz = args.telemetry_hz
        self.last_status = 0
        self.last_mode_req = 0

        self.seq = SEQ_IDLE
        self.seq_t0 = 0
        self.seq_target = 0.0
        self.seq_auto_raise = True
        self.seq_dwell_ms = 3000

    # ---- output helpers
    def say(self, sev, text):
        print(f"[winch] {text}", flush=True)
        if self.vehicle_sysid is not None:
            self.mav.mav.statustext_send(sev, ("Winch: " + text)[:50].encode())

    def send_winch(self, frame: bytes):
        self.port.write(frame)

    def send_tunnel(self, ptype, data: bytes, target=None):
        if self.vehicle_sysid is None:
            return
        if target is None:
            target = self.gcs_sysid if self.gcs_sysid is not None else 0
        payload = list(data) + [0] * (128 - len(data))
        self.mav.mav.tunnel_send(target, 0, ptype, len(data), payload)

    def rangefinder_ok(self):
        return self.rf_distance is not None and now_ms() - self.rf_last < 1000

    def send_status(self):
        flags = (1 if now_ms() - self.winch_last < 2000 else 0) | (2 if self.rangefinder_ok() else 0)
        rf_cm = min(65535, int(self.rf_distance * 100)) if self.rangefinder_ok() else 0
        target_cm = max(0, min(65535, int(self.seq_target * 100)))
        data = struct.pack("<BBBBBHH", 0x81, VERSION, flags, self.seq, self.args.failsafe_action, rf_cm, target_cm)
        self.send_tunnel(PT_CTRL, data)

    # ---- delivery sequence
    def seq_fail(self, reason):
        self.send_winch(cmd_byte(REG_STOP, 0))
        self.seq = SEQ_FAILED
        self.say(SEV_WARNING, "delivery stopped: " + reason)

    def seq_start(self, offset_m, margin_m, auto_raise, dwell_s):
        if now_ms() - self.winch_last > 2000:
            self.say(SEV_WARNING, "no winch data, delivery not started")
            return
        self.seq_auto_raise = auto_raise
        self.seq_dwell_ms = dwell_s * 1000
        self.seq_t0 = now_ms()
        if self.rangefinder_ok():
            height = self.rf_distance
            self.seq_target = height - offset_m - margin_m
            if self.seq_target - self.rope_len > 0.3:
                self.send_winch(cmd_len(REG_LOWER_LEN, self.seq_target - self.rope_len))
                self.seq = SEQ_FAST
                self.say(SEV_INFO, f"delivery: height {height:.2f}m, lowering to {self.seq_target:.2f}m")
                return
        else:
            self.say(SEV_WARNING, "rangefinder not healthy, lowering to touchdown only")
        self.seq_target = 0.0
        self.send_winch(cmd_byte(REG_LOWER_BOTTOM, 0xFF))
        self.seq = SEQ_GROUND

    def seq_update(self):
        if self.seq in (SEQ_IDLE, SEQ_DONE, SEQ_FAILED):
            return
        t = now_ms()
        elapsed = t - self.seq_t0
        st = self.winch_status
        if t - self.winch_last > 3000:
            return self.seq_fail("winch data lost")
        if st == ST_CUT or st >= 10:
            return self.seq_fail(f"winch fault {st}")
        if self.seq == SEQ_FAST:
            if st in (ST_BOTTOM, ST_TOO_LIGHT):
                self.seq, self.seq_t0 = SEQ_TOUCHED, t
            elif self.rope_len >= self.seq_target - 0.15 or (st == ST_HOLD and elapsed > 2000):
                self.send_winch(cmd_byte(REG_LOWER_BOTTOM, 0xFF))
                self.seq, self.seq_t0 = SEQ_GROUND, t
            elif elapsed > 120000:
                self.seq_fail("timeout lowering")
        elif self.seq == SEQ_GROUND:
            if st in (ST_BOTTOM, ST_TOO_LIGHT):
                self.seq, self.seq_t0 = SEQ_TOUCHED, t
                self.say(SEV_INFO, f"touchdown at {self.rope_len:.2f}m")
            elif st == ST_ROPE_OUT:
                self.seq_fail("rope fully out before touchdown")
            elif elapsed > 120000:
                self.seq_fail("timeout waiting for touchdown")
        elif self.seq == SEQ_TOUCHED:
            if elapsed >= self.seq_dwell_ms:
                if self.seq_auto_raise:
                    self.send_winch(cmd_byte(REG_RAISE_FULL, 0xFF))
                    self.seq, self.seq_t0 = SEQ_RAISING, t
                else:
                    self.seq = SEQ_DONE
                    self.say(SEV_INFO, "touchdown, auto raise off")
        elif self.seq == SEQ_RAISING:
            if st == ST_TOP:
                self.seq = SEQ_DONE
                self.say(SEV_INFO, "delivery complete, hook raised")
            elif elapsed > 180000:
                self.seq_fail("timeout raising")

    # ---- inputs
    def on_frame(self, f: bytes):
        forward = True
        if f[1] == 0x03 and len(f) >= 53 and ((f[3] << 8) | f[4]) == 30000:
            # data starts at f[7]
            self.winch_status = f[19]
            self.rope_len = struct.unpack(">h", f[32:34])[0] / 100.0
            self.winch_last = now_ms()
            if (self.winch_status == ST_CUT or self.winch_status >= 10) and self.winch_status != self.last_fault:
                self.say(SEV_CRITICAL, f"fault status {self.winch_status}")
            self.last_fault = self.winch_status
            t = now_ms()
            if self.tlm_hz <= 0 or t - self.last_tlm_fwd < 1000 // self.tlm_hz - 10:
                forward = False
            else:
                self.last_tlm_fwd = t
        if forward:
            self.send_tunnel(PT_RAW, stuff(f))

    def on_ctrl(self, data: bytes, sysid: int):
        cmd = data[0]
        if cmd == 0x01:
            self.gcs_sysid = sysid
            self.last_keepalive = now_ms()
            if self.failsafe_done:
                self.failsafe_done = False
                self.say(SEV_INFO, "Nexus link restored")
        elif cmd == 0x02 and len(data) >= 7:
            offset_cm, margin_cm, auto_raise, dwell = struct.unpack("<HHBB", data[1:7])
            self.seq_start(offset_cm / 100, margin_cm / 100, auto_raise != 0, dwell)
        elif cmd == 0x03:
            self.send_winch(cmd_byte(REG_STOP, 0))
            if self.seq != SEQ_IDLE:
                self.seq = SEQ_IDLE
                self.say(SEV_INFO, "delivery aborted")
        elif cmd == 0x04 and len(data) >= 2:
            self.tlm_hz = data[1]

    def handle_mavlink(self):
        while True:
            try:
                msg = self.mav.recv_match(blocking=False)
            except OSError:
                return      # e.g. UDP socket not ready yet or peer gone; try again next loop
            if msg is None:
                return
            mtype = msg.get_type()
            src_sys, src_comp = msg.get_srcSystem(), msg.get_srcComponent()
            if mtype == "HEARTBEAT" and src_comp == 1 and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                if self.vehicle_sysid != src_sys:
                    self.vehicle_sysid = src_sys
                    self.mav.mav.srcSystem = src_sys      # appear as part of the vehicle to Nexus
                    self.say(SEV_INFO, f"bridge v{VERSION} started")
            elif mtype == "DISTANCE_SENSOR" and src_sys == self.vehicle_sysid and msg.orientation == self.args.rf_orientation:
                if msg.min_distance <= msg.current_distance <= msg.max_distance:
                    self.rf_distance = msg.current_distance / 100.0
                    self.rf_last = now_ms()
            elif mtype == "TUNNEL" and msg.target_system in (0, self.vehicle_sysid):
                data = bytes(msg.payload[:msg.payload_length])
                if msg.payload_type == PT_RAW:
                    if self.seq not in (SEQ_IDLE, SEQ_DONE, SEQ_FAILED):
                        self.seq = SEQ_IDLE
                        self.say(SEV_INFO, "delivery cancelled by manual command")
                    self.send_winch(data)
                elif msg.payload_type == PT_CTRL and data:
                    self.on_ctrl(data, src_sys)

    def check_failsafe(self):
        if self.gcs_sysid is None or self.failsafe_done:
            return
        if now_ms() - self.last_keepalive < self.args.failsafe_timeout * 1000:
            return
        self.failsafe_done = True
        if self.seq not in (SEQ_IDLE, SEQ_DONE, SEQ_FAILED):
            self.say(SEV_WARNING, "Nexus link lost, delivery continues on board")
            return
        if self.winch_status in (ST_LOWERING, ST_RAISING):
            if self.args.failsafe_action == 1:
                self.send_winch(cmd_byte(REG_STOP, 0))
                self.say(SEV_WARNING, "Nexus link lost, winch stopped")
            elif self.args.failsafe_action == 2:
                self.send_winch(cmd_byte(REG_RAISE_FULL, 0xFF))
                self.say(SEV_WARNING, "Nexus link lost, raising winch")

    def run(self):
        print(f"Nexus winch bridge v{VERSION}: {self.args.serial} <-> {self.args.mavlink}", flush=True)
        while True:
            data = self.port.read(512)
            if data:
                for f in self.parser.push(data):
                    self.on_frame(f)
            t = now_ms()
            if t - self.winch_last > 2000 and t - self.last_mode_req > 2000:
                self.send_winch(cmd_byte(REG_COMM_MODE, 1))
                self.last_mode_req = t
            self.handle_mavlink()
            self.seq_update()
            self.check_failsafe()
            if t - self.last_status >= 1000:
                self.last_status = t
                self.send_status()
            time.sleep(0.01)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--serial", required=True, help="winch serial device, e.g. /dev/ttyUSB0")
    p.add_argument("--mavlink", required=True, help="pymavlink connection string, e.g. udpout:127.0.0.1:14560")
    p.add_argument("--failsafe-action", type=int, default=1, choices=(0, 1, 2), help="link loss during a manual move: 0 nothing, 1 stop, 2 raise")
    p.add_argument("--failsafe-timeout", type=float, default=5.0, help="seconds without Nexus before the failsafe acts")
    p.add_argument("--telemetry-hz", type=int, default=5, help="winch telemetry frames forwarded to Nexus per second")
    p.add_argument("--rf-orientation", type=int, default=25, help="rangefinder orientation for smart lower (25 = down)")
    args = p.parse_args()
    try:
        Bridge(args).run()
    except KeyboardInterrupt:
        sys.exit(0)


if __name__ == "__main__":
    main()

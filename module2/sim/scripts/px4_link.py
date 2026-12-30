"""What PX4 thinks: its estimated position and attitude, received over MAVLink.

PX4 is asked for an extra MAVLink link that streams to one of our UDP ports, so this does not get
in the way of QGroundControl (port 14550) or the flight scripts (port 14540).

    link = Px4Link(remote=14570)
    link.wait(5)          True when data arrives
    link.pos              (east, north, up) in m, launch pad at 0, 0, 0
    link.att              (roll, pitch, yaw) in degrees; yaw = compass heading of the nose
    link.gps              (latitude, longitude in degrees, height above sea level in m)

The height comes from the height above sea level: PX4 sometimes starts its local height a few
metres off (it keeps the first, still inaccurate, GPS height as its zero).
"""
import json
import math
import os
import socket
import struct
import subprocess
import threading
import time

PX4_BUILD = os.path.join(os.environ.get("PX4_DIR", os.path.expanduser("~/px4-module2/PX4-Autopilot")),
                         "build", "px4_sitl_default")
# message id: (name, extra checksum byte, payload length)
MESSAGES = {30: ("ATTITUDE", 39, 28), 32: ("LOCAL_POSITION_NED", 185, 28), 33: ("GLOBAL_POSITION_INT", 104, 28)}


with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "scenario.json")) as _f:
    PAD_ALT = json.load(_f)["origin_elev_m"] + 0.3      # height above sea level of the drone standing on the pad


def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def parse(pkt):
    """(message id, payload) of every message we know in one MAVLink v1/v2 datagram."""
    i = 0
    while i < len(pkt):
        if pkt[i] == 0xFD and i + 10 <= len(pkt):                     # MAVLink 2
            n = pkt[i + 1]
            end = i + 10 + n + 2 + (13 if pkt[i + 2] & 1 else 0)
            msgid = pkt[i + 7] | pkt[i + 8] << 8 | pkt[i + 9] << 16
            hdr, crc_at = pkt[i + 1:i + 10], i + 10 + n
        elif pkt[i] == 0xFE and i + 6 <= len(pkt):                    # MAVLink 1
            n = pkt[i + 1]
            end = i + 6 + n + 2
            msgid = pkt[i + 5]
            hdr, crc_at = pkt[i + 1:i + 6], i + 6 + n
        else:
            i += 1
            continue
        if end > len(pkt):
            break
        if msgid in MESSAGES:
            _, extra, length = MESSAGES[msgid]
            payload = pkt[crc_at - n:crc_at]
            if x25(bytes([extra]), x25(payload, x25(hdr))) == struct.unpack_from("<H", pkt, crc_at)[0]:
                yield msgid, payload + bytes(max(0, length - len(payload)))   # v2 trims trailing zeros
        i = end


class Px4Link:
    def __init__(self, remote, instance=None, pad=(0.0, 0.0, 0.0), rate=20):
        if instance is None:
            instance = int(os.environ.get("MODULE2_MAVLINK_PORT", "14540")) - 14540
        self.pad, self.pos, self.att, self.gps, self.last = pad, None, None, None, 0.0
        self.error = ""
        port = remote + instance
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(1.0)
        base = [os.path.join(PX4_BUILD, "bin", "px4-mavlink"), "--instance", str(instance)]
        try:
            r = subprocess.run(base + ["start", "-u", str(port + 40), "-o", str(port), "-m", "custom",
                                       "-r", "40000"], capture_output=True, text=True, timeout=10)
            out = (r.stdout + r.stderr).strip()
            if r.returncode != 0 and "already" not in out:
                self.error = out
            for name, _, _ in MESSAGES.values():
                subprocess.run(base + ["stream", "-u", str(port + 40), "-s", name, "-r", str(rate)],
                               capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as e:
            self.error = str(e)
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            try:
                pkt = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            for msgid, b in parse(pkt):
                if msgid == 32:
                    north, east, down = struct.unpack_from("<I3f", b)[1:4]
                    up = -down
                    if self.gps and abs(self.gps[2] - PAD_ALT - up) < 10:       # not in a world somewhere else
                        up = self.gps[2] - PAD_ALT
                    self.pos = (self.pad[0] + east, self.pad[1] + north, self.pad[2] + up)
                    self.last = time.time()
                elif msgid == 30:
                    roll, pitch, yaw = (math.degrees(v) for v in struct.unpack_from("<I3f", b)[1:4])
                    self.att = (roll, pitch, yaw % 360.0)
                elif msgid == 33:
                    lat, lon, alt = struct.unpack_from("<I3i", b)[1:4]
                    self.gps = (lat * 1e-7, lon * 1e-7, alt * 1e-3)

    def fresh(self):
        return self.pos is not None and time.time() - self.last < 1.0

    def wait(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            if self.fresh():
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.sock.close()

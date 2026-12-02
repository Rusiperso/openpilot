#!/usr/bin/env python3
"""
Two-way link between the TmapNda phone app and this device.

phone -> device : UDP 7706, JSON ({"nSdiType", "nSdiSpeedLimit", "nSdiDist", "nTBTDist", ...})
device -> phone : UDP 7705, JSON ({"Carrot2", "active", "v_ego_kph", "sdi_dist", "tbt_dist", ...})

The phone shows "connected" as soon as it receives anything on 7705. Camera data is handed to the planner through
NDA_CAMERA_PATH (see nda_camera.py).
"""
import json
import os
import socket
import time

from cereal import messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.frogpilot.controls.lib.nda_camera import NDA_CAMERA_PATH, camera_speed_cap

RX_PORT = 7706
TX_PORT = 7705
PHONE_TIMEOUT_S = 5.
DISCOVERY_PERIOD_S = 1.
VERSION = "frog-nda-1"


def write_camera_file(path: str, data: dict) -> None:
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    json.dump(data, f)
  os.replace(tmp, path)


def make_socket(bind: bool) -> socket.socket:
  s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
  if bind:
    s.bind(("0.0.0.0", RX_PORT))
  s.setblocking(False)
  return s


def main():
  sm = messaging.SubMaster(['carState', 'controlsState'])
  rx = make_socket(True)
  tx = make_socket(False)
  rk = Ratekeeper(20, print_delay_threshold=None)

  phone_ip = None
  last_rx = 0.
  last_discovery = 0.
  was_alive = False
  cam = {"type": 0, "limit": 0, "dist": 0, "tbt": 0, "block_type": -1, "block_dist": 0}

  while True:
    sm.update(0)
    now = time.monotonic()

    while True:
      try:
        data, addr = rx.recvfrom(4096)
      except BlockingIOError:
        break
      except OSError:
        cloudlog.exception("nda_bridge recv failed")
        break
      try:
        msg = json.loads(data.decode("utf-8"))
      except ValueError:
        continue
      if not isinstance(msg, dict):
        continue
      phone_ip = addr[0]
      last_rx = now
      cam = {
        "type": int(msg.get("nSdiType", 0) or 0),
        "limit": int(msg.get("nSdiSpeedLimit", 0) or 0),
        "dist": int(msg.get("nSdiDist", 0) or 0),
        "tbt": int(msg.get("nTBTDist", 0) or 0),
        "block_type": int(msg.get("nSdiBlockType", -1) or -1),
        "block_dist": int(msg.get("nSdiBlockDist", 0) or 0),
      }

    phone_alive = phone_ip is not None and now - last_rx < PHONE_TIMEOUT_S
    if phone_alive != was_alive:
      cloudlog.warning(f"nda_bridge: phone {'connected from ' + str(phone_ip) if phone_alive else 'lost'}, camera={cam}")
      was_alive = phone_alive

    if phone_alive:
      try:
        write_camera_file(NDA_CAMERA_PATH, {"t": last_rx, **{k: cam[k] for k in ("type", "limit", "dist", "block_type", "block_dist")}})
      except OSError:
        cloudlog.exception("nda_bridge camera file write failed")

    status = {
      "Carrot2": VERSION,
      "active": bool(sm['controlsState'].enabled),
      "trafficState": 0,
      "xState": 0,
      "v_ego_kph": float(sm['carState'].vEgo) * 3.6,
      "sdi_dist": cam["dist"] if phone_alive else 0,
      "tbt_dist": cam["tbt"] if phone_alive else 0,
      # one-line summary of what this side sees; the phone app writes it into its own log (which goes to the owner's NAS)
      "nda_dbg": {
        "v": VERSION,
        "link": phone_alive,
        "v_kph": round(float(sm['carState'].vEgo) * 3.6, 1),
        "on": bool(sm['controlsState'].enabled),
        "cam": [cam["type"], cam["limit"], cam["dist"], cam["block_type"], cam["block_dist"]] if phone_alive else [],
        "cap_kph": round(camera_speed_cap(cam["limit"], cam["dist"]) * 3.6, 1) if phone_alive and cam["limit"] > 0 and cam["dist"] > 0 else 0,
        "age_s": round(now - last_rx, 1) if last_rx else -1,
      },
    }
    payload = json.dumps(status).encode("utf-8")

    try:
      if phone_alive:
        tx.sendto(payload, (phone_ip, TX_PORT))
      elif now - last_discovery >= DISCOVERY_PERIOD_S:
        last_discovery = now
        tx.sendto(payload, ("255.255.255.255", TX_PORT))
    except OSError:
      pass  # network not up yet

    rk.keep_time()


if __name__ == "__main__":
  main()

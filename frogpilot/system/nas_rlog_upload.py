#!/usr/bin/env python3
"""
Uploads the rlog.zst of finished drive segments to the owner's Synology NAS (File Station API).
Camera video (qcamera/fcamera ...) is NOT uploaded. The nda_bridge connection log lines are inside rlog (logMessage).

Settings live OUTSIDE the repository in /data/nas_rlog_upload.json (nothing happens while the file is missing):
  {"host": "example.synology.me", "user": "...", "pass": "...", "dir": "/logs/comma"}
NAS layout: dir/<DongleId>/<segment folder name>/rlog.zst (same shape as on the device).
A finished segment gets an rlog.nas_done marker so it is not uploaded twice. Files on the device are never deleted here.
"""
import json
import os
import re
import time

import requests

from openpilot.common.params import Params
from openpilot.system.hardware.hw import Paths

CONFIG_PATH = "/data/nas_rlog_upload.json"
DONE_MARK = "rlog.nas_done"
RLOG_NAMES = ("rlog.zst", "rlog.bz2", "rlog")
POLL_INTERVAL = 60.0
FAIL_BACKOFF = 300.0
MAX_PER_ROUND = 30
INITIAL_DELAY = 60.0
RECENT_WRITE_S = 30.0   # newest segment written this recently = still driving


def _load_config():
  try:
    with open(CONFIG_PATH) as f:
      c = json.load(f)
    host = str(c.get("host", "")).replace("https://", "").strip().strip("/")
    user, pw = str(c.get("user", "")), str(c.get("pass", ""))
    base = "/" + str(c.get("dir", "")).strip().strip("/")
    if not (host and user and pw and base != "/"):
      return None
    return host, user, pw, base
  except Exception:
    return None


def _pending() -> list[tuple[str, str]]:
  """(segment folder name, rlog path) to upload. Skips folders with a .lock and the segment still being recorded."""
  root = Paths.log_root()
  try:
    dirs = sorted((d for d in os.listdir(root) if "--" in d and os.path.isdir(os.path.join(root, d))),
                  key=lambda d: os.path.getctime(os.path.join(root, d)))
  except OSError:
    return []
  if dirs:
    newest = os.path.join(root, dirs[-1])
    try:
      newest_mtime = max([os.path.getmtime(newest)] + [os.path.getmtime(os.path.join(newest, n)) for n in os.listdir(newest)])
    except OSError:
      newest_mtime = time.time()
    if time.time() - newest_mtime < RECENT_WRITE_S:
      dirs = dirs[:-1]
  out = []
  for d in dirs:
    p = os.path.join(root, d)
    try:
      names = os.listdir(p)
    except OSError:
      continue
    if DONE_MARK in names or any(n.endswith(".lock") for n in names):
      continue
    rlog = next((os.path.join(p, n) for n in RLOG_NAMES if n in names), None)
    if rlog:
      out.append((d, rlog))
  return out


class _Nas:
  def __init__(self, host, user, pw, base):
    self.url = f"https://{host}/webapi/entry.cgi"
    self.user, self.pw, self.base = user, pw, base
    self.s = requests.Session()
    self.sid = ""

  def login(self):
    r = self.s.post(self.url, data={"api": "SYNO.API.Auth", "version": "6", "method": "login", "account": self.user,
                                    "passwd": self.pw, "session": "FileStation", "format": "sid"}, timeout=(10, 30)).json()
    if not r.get("success"):
      raise RuntimeError(f"NAS login failed code={r.get('error', {}).get('code')}")
    self.sid = r["data"]["sid"]

  def logout(self):
    try:
      self.s.post(self.url, data={"api": "SYNO.API.Auth", "version": "6", "method": "logout",
                                  "session": "FileStation", "_sid": self.sid}, timeout=(10, 15))
    except Exception:
      pass

  def upload(self, remote_dir: str, filename: str, path: str):
    with open(path, "rb") as f:
      r = self.s.post(self.url, params={"api": "SYNO.FileStation.Upload", "version": "2", "method": "upload", "_sid": self.sid},
                      data={"path": remote_dir, "create_parents": "true", "overwrite": "true"},
                      files={"file": (filename, f, "application/octet-stream")}, timeout=(10, 180)).json()
    if not r.get("success"):
      raise RuntimeError(f"NAS upload failed code={r.get('error', {}).get('code')}")


KEEP_DAYS = 7           # delete NAS segment folders whose date is older than this
CLEAN_INTERVAL = 3600.0
SEG_RE = re.compile(r"^(\d{4}-\d{2}-\d{2})--")


def _cleanup(nas: "_Nas", dongle: str) -> None:
  """In dir/<DongleId>, delete only segment folders (name starts with a date) older than KEEP_DAYS."""
  folder = f"{nas.base}/{dongle}"
  r = nas.s.post(nas.url, data={"api": "SYNO.FileStation.List", "version": "2", "method": "list",
                                "folder_path": folder, "_sid": nas.sid}, timeout=(10, 30)).json()
  if not r.get("success"):
    return
  limit = time.strftime("%Y-%m-%d", time.localtime(time.time() - KEEP_DAYS * 86400))
  old = [f"{folder}/{f['name']}" for f in r["data"].get("files", [])
         if (m := SEG_RE.match(f.get("name", ""))) and m.group(1) <= limit]
  for i in range(0, len(old), 50):
    nas.s.post(nas.url, data={"api": "SYNO.FileStation.Delete", "version": "1", "method": "delete",
                              "path": ",".join(old[i:i + 50]), "_sid": nas.sid}, timeout=(10, 60))
  if old:
    print(f"[nas_rlog_upload] cleaned {len(old)} old segment folders", flush=True)


def main() -> None:
  params = Params()
  time.sleep(INITIAL_DELAY)
  last_clean = 0.0
  while True:
    wait = POLL_INTERVAL
    try:
      cfg = _load_config()
      if cfg:
        todo = _pending()[:MAX_PER_ROUND]
        clean = (time.time() - last_clean) >= CLEAN_INTERVAL
        if todo or clean:
          dongle = (params.get("DongleId") or b"unknown")
          dongle = dongle.decode() if isinstance(dongle, bytes) else str(dongle)
          nas = _Nas(*cfg)
          nas.login()
          try:
            if clean:
              _cleanup(nas, dongle)
              last_clean = time.time()
            for seg, rlog in todo:
              nas.upload(f"{nas.base}/{dongle}/{seg}", os.path.basename(rlog), rlog)
              open(os.path.join(os.path.dirname(rlog), DONE_MARK), "w").close()
              print(f"[nas_rlog_upload] uploaded {seg}", flush=True)
          finally:
            nas.logout()
    except Exception as exc:
      print(f"[nas_rlog_upload] error: {exc}", flush=True)
      wait = FAIL_BACKOFF
    time.sleep(wait)


if __name__ == "__main__":
  main()

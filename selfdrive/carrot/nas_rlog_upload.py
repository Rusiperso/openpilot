#!/usr/bin/env python3
"""
재억 요청(2026-11-21) - 주행이 끝난 구간의 rlog.zst만 재억 NAS(시놀로지 File Station)로 올림.
영상(qcamera/fcamera 등)은 올리지 않음(필요해지면 나중에 추가). 문제시 원복

설정 파일 /data/nas_rlog_upload.json (없으면 아무것도 안 하고 놀고 있음):
  {"host": "g4nas.my", "user": "...", "pass": "...", "dir": "/tndalogs/comma"}
NAS에는 dir/<DongleId>/<구간폴더이름>/rlog.zst 로 저장(콤마 안 폴더 모양과 같게).
올린 구간은 콤마 안 구간 폴더에 rlog.nas_done 표식을 남겨 다시 안 올림.
콤마 안 파일은 지우지 않음(공간 부족하면 기존 deleter가 알아서 오래된 것부터 지움).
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


def _pending(onroad: bool) -> list[tuple[str, str]]:
  """올릴 (구간폴더이름, rlog 경로) 목록. 기록 중인 가장 최근 폴더와 .lock 있는 폴더는 건너뜀."""
  root = Paths.log_root()
  try:
    dirs = sorted((d for d in os.listdir(root) if "--" in d and os.path.isdir(os.path.join(root, d))),
                  key=lambda d: os.path.getctime(os.path.join(root, d)))
  except OSError:
    return []
  if onroad and dirs:
    dirs = dirs[:-1]  # 지금 기록 중인 구간은 제외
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
      raise RuntimeError(f"NAS 로그인 실패 code={r.get('error', {}).get('code')}")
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
      raise RuntimeError(f"NAS 업로드 실패 code={r.get('error', {}).get('code')}")


KEEP_DAYS = 7           # NAS에서 이 일수보다 오래된 날짜의 구간 폴더 삭제(금~일 여행 후 목요일까지 볼 수 있게 7일)
CLEAN_INTERVAL = 3600.0
SEG_RE = re.compile(r"^(\d{4}-\d{2}-\d{2})--")


def _cleanup(nas: "_Nas", dongle: str) -> None:
  """dir/<DongleId> 안에서 구간 폴더 이름의 날짜가 KEEP_DAYS보다 오래된 것만 삭제(다른 이름은 건드리지 않음)."""
  folder = f"{nas.base}/{dongle}"
  r = nas.s.post(nas.url, data={"api": "SYNO.FileStation.List", "version": "2", "method": "list",
                                "folder_path": folder, "_sid": nas.sid}, timeout=(10, 30)).json()
  if not r.get("success"):
    return
  limit = time.strftime("%Y-%m-%d", time.localtime(time.time() - KEEP_DAYS * 86400))
  old = [f"{folder}/{f['name']}" for f in r["data"].get("files", [])
         if (m := SEG_RE.match(f.get("name", ""))) and m.group(1) <= limit]  # 월요일에 지난주 월요일(7일 전) 분이 지워짐 → 항상 최근 7일(오늘 포함)만 남음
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
        onroad = params.get_bool("IsOnroad")
        todo = _pending(onroad)[:MAX_PER_ROUND]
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

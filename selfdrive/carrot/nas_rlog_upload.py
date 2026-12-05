#!/usr/bin/env python3
"""
재억 요청(2026-11-21) - 주행이 끝난 구간의 rlog.zst만 재억 NAS(시놀로지 File Station)로 올림.
영상(qcamera/fcamera 등)은 올리지 않음(필요해지면 나중에 추가). 문제시 원복

설정 파일 /data/nas_rlog_upload.json (없으면 아무것도 안 하고 놀고 있음):
  {"host": "g4nas.my", "user": "...", "pass": "...", "dir": "/tndalogs/comma"}
NAS에는 dir/<DongleId>/<구간폴더이름>/rlog.zst 로 저장(콤마 안 폴더 모양과 같게).
2026-12-05 재억 요청: 1분짜리 구간을 따로 올리지 않고, 운전이 끝나면 그 운전의 구간들을 이어붙여
한 파일(dir/<DongleId>/<운전이름>/rlog.zst)로 올림. (zst 파일은 이어붙여도 그대로 읽힘 - 콤마에서 확인) 문제시 원복
올린 구간은 콤마 안 구간 폴더에 rlog.nas_done 표식을 남겨 다시 안 올림.
콤마 안 파일은 지우지 않음(공간 부족하면 기존 deleter가 알아서 오래된 것부터 지움).
"""
import json
import os
import re
import shutil
import subprocess
import time

import requests

from openpilot.common.params import Params
from openpilot.system.hardware.hw import Paths

CONFIG_PATH = "/data/nas_rlog_upload.json"
DONE_MARK = "rlog.nas_done"
RLOG_NAMES = ("rlog.zst",)  # 이어붙이기는 zst끼리만 안전함
POLL_INTERVAL = 60.0
FAIL_BACKOFF = 300.0
MAX_FILE_BYTES = 400 * 1000 * 1000  # 한 파일 최대 크기(이보다 큰 운전은 나눠 올림)
MAX_PER_ROUND = 1       # 한 번에 운전 1개(여러 구간을 합친 한 파일)
DRIVE_QUIET_SEC = 180.0  # 마지막 구간 파일이 이 시간 동안 안 바뀌면 운전이 끝난 걸로 봄
MERGE_TMP = "/data/nas_rlog_merge.tmp"  # 합친 파일 임시 저장(/data는 넉넉함, /tmp는 150MB뿐)
SEG_SPLIT = re.compile(r"^(.+)--(\d+)$")
INITIAL_DELAY = 60.0
HOME_SSID = ""  # 비어 있으면 아무 와이파이나 가능. 설정파일에 "ssid": "U+NetC2A3" 를 넣으면 그 이름 와이파이에서만 올림


def _on_home_wifi() -> bool:
  try:
    with open(CONFIG_PATH) as f:
      ssid = str(json.load(f).get("ssid", HOME_SSID))
    if not ssid:
      return True
    out = subprocess.run(["nmcli", "-t", "-f", "active,ssid", "dev", "wifi"], capture_output=True, text=True, timeout=10).stdout
    return any(l.startswith("yes:") and l[4:].startswith(ssid) for l in out.splitlines())
  except Exception:
    return False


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


def _pending(onroad: bool) -> list[tuple[str, list[tuple[int, str, str]], bool]]:
  """올릴 운전 목록: (운전이름, [(구간번호, 구간폴더경로, rlog경로)...], 일부만여부).
  지금 달리는 운전, .lock 있는 운전, 마지막 구간이 방금까지 바뀌던 운전은 건너뜀."""
  root = Paths.log_root()
  try:
    names = os.listdir(root)
  except OSError:
    return []
  routes: dict[str, list[tuple[int, str]]] = {}
  for d in names:
    m = SEG_SPLIT.match(d)
    p = os.path.join(root, d)
    if m and os.path.isdir(p):
      routes.setdefault(m.group(1), []).append((int(m.group(2)), p))
  if not routes:
    return []

  def newest(r: str) -> float:
    try:
      return max(os.path.getctime(p) for _, p in routes[r])
    except OSError:
      return 0.0

  order = sorted(routes, key=newest)
  if onroad:
    order = order[:-1]  # 지금 달리는 운전은 제외
  now = time.time()
  out = []
  for r in order:
    segs = sorted(routes[r])
    todo = []
    busy = False
    for n, p in segs:
      try:
        files = os.listdir(p)
      except OSError:
        continue
      if any(f.endswith(".lock") for f in files):
        busy = True
        break
      if DONE_MARK in files:
        continue
      rlog = next((os.path.join(p, f) for f in RLOG_NAMES if f in files), None)
      if rlog:
        todo.append((n, p, rlog))
    if busy or not todo:
      continue
    try:
      last_change = max(os.path.getmtime(rlog) for _, _, rlog in todo)
    except OSError:
      continue
    if now - last_change < DRIVE_QUIET_SEC:
      continue
    out.append((r, todo, len(todo) != len(segs)))
  return out


def _merge(todo: list[tuple[int, str, str]], tmp: str) -> int:
  """구간 rlog.zst들을 번호 순서로 이어붙여 tmp에 저장하고 크기를 돌려줌."""
  with open(tmp, "wb") as out:
    for _, _, rlog in todo:
      with open(rlog, "rb") as f:
        shutil.copyfileobj(f, out, 1 << 20)
  return os.path.getsize(tmp)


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
                      files={"file": (filename, f, "application/octet-stream")}, timeout=(10, 3600)).json()
    if not r.get("success"):
      raise RuntimeError(f"NAS 업로드 실패 code={r.get('error', {}).get('code')}")


KEEP_DAYS = 7           # NAS에서 이 일수보다 오래된 날짜의 구간 폴더 삭제(금~일 여행 후 목요일까지 볼 수 있게 7일)
CLEAN_INTERVAL = 3600.0
SEG_RE = re.compile(r"^(\d{4}-\d{2}-\d{2})(?:--|$)")


def _cleanup(nas: "_Nas", dongle: str) -> None:
  """dir/<DongleId> 안에서 구간 폴더 이름의 날짜가 KEEP_DAYS보다 오래된 것만 삭제(다른 이름은 건드리지 않음)."""
  folder = nas.base  # 2026-12-05: 날짜 폴더가 base 바로 아래에 있음
  r = nas.s.post(nas.url, data={"api": "SYNO.FileStation.List", "version": "2", "method": "list",
                                "folder_path": folder, "additional": '["time"]', "_sid": nas.sid}, timeout=(10, 30)).json()
  if not r.get("success"):
    return
  now = time.time()
  limit = time.strftime("%Y-%m-%d", time.localtime(now - KEEP_DAYS * 86400))
  old = []
  for f in r["data"].get("files", []):
    name = f.get("name", "")
    if (m := SEG_RE.match(name)):
      if m.group(1) <= limit:  # 월요일에 지난주 월요일(7일 전) 분이 지워짐 → 항상 최근 7일(오늘 포함)만 남음
        old.append(f"{folder}/{name}")
    elif "--" in name:
      # 2026-12-05: 구간 폴더 이름이 번호(00000391--해시--7)라 날짜가 없음 → NAS가 알려주는 폴더 수정 시각으로 7일 판단. #문제시 원복
      mtime = (f.get("additional") or {}).get("time", {}).get("mtime", 0)
      if 0 < mtime < now - KEEP_DAYS * 86400:
        old.append(f"{folder}/{name}")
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
      if cfg and _on_home_wifi():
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
            for route, allsegs, partial in todo:
              # 2026-12-05: NAS가 700MB쯤 되는 한 번 업로드를 끊어서(시험 확인) 400MB 넘는 운전은 시간순으로 나눠 올림
              groups, cur, cur_sz = [], [], 0
              for sg in allsegs:
                sz = os.path.getsize(sg[2])
                if cur and cur_sz + sz > MAX_FILE_BYTES:
                  groups.append(cur)
                  cur, cur_sz = [], 0
                cur.append(sg)
                cur_sz += sz
              if cur:
                groups.append(cur)
              for segs in groups:
                need = sum(os.path.getsize(r) for _, _, r in segs)
                if shutil.disk_usage(os.path.dirname(MERGE_TMP)).free < need + (2 << 30):
                  print(f"[nas_rlog_upload] skip {route}: not enough free space to merge", flush=True)
                  break
                try:
                  size = _merge(segs, MERGE_TMP)
                  # NAS에는 날짜 폴더/시작-끝 시각.zst 로 저장(운전 번호 대신 보기 쉬운 이름)
                  t0 = os.path.getmtime(segs[0][2]) - 60
                  t1 = os.path.getmtime(segs[-1][2])
                  name = f"{time.strftime('%H시%M분', time.localtime(t0))}-{time.strftime('%H시%M분', time.localtime(t1))}"
                  name += (f"_일부{segs[0][0]}-{segs[-1][0]}" if partial else "") + ".zst"
                  day = time.strftime("%Y-%m-%d", time.localtime(t0))
                  nas.upload(f"{nas.base}/{day}", name, MERGE_TMP)
                finally:
                  try:
                    os.remove(MERGE_TMP)
                  except OSError:
                    pass
                for _, p, _ in segs:
                  open(os.path.join(p, DONE_MARK), "w").close()
                print(f"[nas_rlog_upload] uploaded {route}: {len(segs)} segments, {size / 1e6:.0f} MB as {name}", flush=True)
          finally:
            nas.logout()
    except Exception as exc:
      print(f"[nas_rlog_upload] error: {exc!r}", flush=True)
      wait = FAIL_BACKOFF
    time.sleep(wait)


if __name__ == "__main__":
  main()

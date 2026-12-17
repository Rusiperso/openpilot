# 2026-12-18 자동 추월 가속 신호
# 차선변경 쪽(desire_helper, modeld 프로그램)이 "추월 가속 중"이라고 파일로 알리면,
# 속도 쪽(card.py, carrot_serv.py)이 그 파일을 읽어 설정속도와 도로 규정속도 한계를 같이 올린다.
# 파일 수정 시각이 1.5초 넘게 낡으면 자동으로 꺼짐 취급 → 보내는 쪽이 죽어도 가속이 남지 않는다.
# 문제시 원복: 이 파일 삭제 + desire_helper / card.py / carrot_serv.py 의 "추월 가속" 표시 블록 삭제
import os
import time

FLAG_PATH = "/dev/shm/auto_overtake_boost"
STALE_SEC = 1.5
_READ_PERIOD_SEC = 0.1

_cache_time = 0.0
_cache_ratio = 1.0


def write_boost(percent: int):
  """보내는 쪽: 추월 가속을 켠다(파일 갱신). 호출 간격은 호출하는 쪽에서 조절."""
  try:
    with open(FLAG_PATH, "w") as f:
      f.write(str(int(percent)))
  except Exception:
    pass


def clear_boost():
  """보내는 쪽: 추월 가속을 끈다."""
  try:
    os.remove(FLAG_PATH)
  except FileNotFoundError:
    pass
  except Exception:
    pass


def read_boost_ratio() -> float:
  """받는 쪽: 속도에 곱할 값을 돌려준다. 가속 중이 아니면 1.0, +10%면 1.1. 0.1초마다만 파일을 확인."""
  global _cache_time, _cache_ratio
  now = time.monotonic()
  if now - _cache_time < _READ_PERIOD_SEC:
    return _cache_ratio
  _cache_time = now
  ratio = 1.0
  try:
    if time.time() - os.path.getmtime(FLAG_PATH) < STALE_SEC:
      with open(FLAG_PATH) as f:
        percent = int(f.read().strip() or "0")
      if 0 < percent <= 30:   # 이상한 값 방어: 최대 +30%
        ratio = 1.0 + percent * 0.01
  except Exception:
    ratio = 1.0
  _cache_ratio = ratio
  return ratio


# ─── 추월 안내음 신호 (2026-12-18) ───
# 차선변경 쪽이 추월 시작("left") / 우측 복귀 시작("right")을 알리면, 속도 계획 쪽이 take_announce()로
# 새 안내가 있을 때 한 번만 그 종류를 받는다. 3초 넘게 낡은 요청은 무시.
ANNOUNCE_PATH = "/dev/shm/auto_overtake_announce"
_ANNOUNCE_MAX_AGE_SEC = 3.0
_last_announce_mtime = 0.0


def announce(kind: str):
  """보내는 쪽: 안내음을 요청한다. kind = "left"(추월 시작) 또는 "right"(우측 복귀 시작)."""
  try:
    with open(ANNOUNCE_PATH, "w") as f:
      f.write(kind)
  except Exception:
    pass


def take_announce():
  """받는 쪽: 아직 처리 안 한 새 요청이 있으면 종류("left"/"right")를, 없으면 None을 한 번만 돌려준다."""
  global _last_announce_mtime
  try:
    mtime = os.path.getmtime(ANNOUNCE_PATH)
    if mtime <= _last_announce_mtime:
      return None
    _last_announce_mtime = mtime
    if time.time() - mtime >= _ANNOUNCE_MAX_AGE_SEC:
      return None
    with open(ANNOUNCE_PATH) as f:
      kind = f.read().strip()
    return kind if kind in ("left", "right") else None
  except Exception:
    return None

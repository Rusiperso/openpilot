# 2026-12-21 턴 깜빡이 유지 신호
# 턴 안내(atc/fork/turn) 때문에 차선변경을 하면, 차선변경이 끝나도 턴이 끝날 때까지 깜빡이를 켜 둔다.
# 차선변경 쪽(desire_helper, modeld 프로그램)이 파일로 방향을 알리면 controlsd 가 읽어 램프를 켠다.
# 파일 수정 시각이 0.6초 넘게 낡으면 꺼짐 취급 → 보내는 쪽이 죽어도 깜빡이가 남지 않는다.
# 문제시 원복: 이 파일 삭제 + desire_helper / controlsd 의 "턴 깜빡이 유지" 블록 삭제
import os
import time

FLAG_PATH = "/dev/shm/turn_blinker_keep"
STALE_SEC = 0.6
_READ_PERIOD_SEC = 0.05

_cache_time = 0.0
_cache_dir = 0


def write_keep(direction: int):
  """보내는 쪽: direction 1=왼쪽, 2=오른쪽. 매 주기 호출해 파일 시각을 갱신한다."""
  try:
    with open(FLAG_PATH, "w") as f:
      f.write(str(int(direction)))
  except Exception:
    pass


def clear_keep():
  try:
    os.remove(FLAG_PATH)
  except Exception:
    pass


def read_keep() -> int:
  """받는 쪽: 0 없음, 1 왼쪽, 2 오른쪽."""
  global _cache_time, _cache_dir
  now = time.monotonic()
  if now - _cache_time < _READ_PERIOD_SEC:
    return _cache_dir
  _cache_time = now
  d = 0
  try:
    if time.time() - os.path.getmtime(FLAG_PATH) < STALE_SEC:
      with open(FLAG_PATH) as f:
        v = int(f.read().strip() or "0")
      if v in (1, 2):
        d = v
  except Exception:
    d = 0
  _cache_dir = d
  return d

"""
NDA(TmapNda) phone app camera data -> cruise speed cap.

nda_bridge writes the latest camera packet to a tiny shared file; the longitudinal planner asks this class for a
speed cap. The cap only ever LOWERS the cruise target, and it is ignored when data is stale or implausible.

The math is the same as carrot (selfdrive/carrot/carrot_serv.py: _update_sdi + calculate_current_speed), using
carrot's default settings: AutoNaviSpeedCtrlEnd=10 s, AutoNaviSpeedDecelRate=1.0 m/s^2, AutoNaviSpeedSafetyFactor=100%,
AutoNaviSpeedCtrlMode=3 (speed cameras, bumps are not used here, mobile cameras included).
"""
import json
import math
import time

from openpilot.common.conversions import Conversions as CV

NDA_CAMERA_PATH = "/dev/shm/nda_camera.json"

# nSdiType values carrot slows down for.
CAMERA_TYPES = frozenset({0, 1, 2, 3, 4, 7, 8, 75, 76})
SECTION_BLOCK_TYPES = frozenset({2, 3})  # nSdiBlockType: 2 = inside a section-enforcement zone, 3 = zone ending

CTRL_END_S = 10.       # carrot AutoNaviSpeedCtrlEnd: finish slowing down this many seconds before the camera
DECEL_RATE = 1.0       # carrot AutoNaviSpeedDecelRate (x0.01 in its settings): m/s^2
SAFETY_FACTOR = 1.0    # carrot AutoNaviSpeedSafetyFactor (x0.01 in its settings)

# extra safety on top of carrot
STALE_S = 1.5          # ignore data older than this
MIN_LIMIT_KPH = 30     # never command below this


def camera_speed_cap(limit_kph: float, dist_m: float) -> float:
  """carrot calculate_current_speed(): highest speed (m/s) from which DECEL_RATE braking still reaches the limit
  CTRL_END_S seconds before the camera."""
  v_lim = limit_kph * CV.KPH_TO_MS
  decel_dist = dist_m - v_lim * CTRL_END_S
  if decel_dist <= 0:
    return v_lim
  return math.sqrt(v_lim ** 2 + 2. * DECEL_RATE * decel_dist)


class NdaCameraLimit:
  def __init__(self, path: str = NDA_CAMERA_PATH, clock=time.monotonic):
    self.path = path
    self.clock = clock

  def get_cap(self) -> float | None:
    """Speed cap in m/s, or None when there is no valid camera ahead."""
    try:
      with open(self.path) as f:
        d = json.load(f)
      if self.clock() - float(d["t"]) > STALE_S:
        return None
      cam_type = int(d["type"])
      limit = float(d["limit"]) * SAFETY_FACTOR
      dist = float(d["dist"])
      block_type = int(d.get("block_type", -1))
      block_dist = float(d.get("block_dist", 0))
    except (OSError, ValueError, KeyError, TypeError):
      return None

    if cam_type not in CAMERA_TYPES or limit < MIN_LIMIT_KPH:
      return None

    if block_type in SECTION_BLOCK_TYPES:
      # section enforcement: carrot holds the limit for the whole section
      return limit * CV.KPH_TO_MS if block_dist > 0 else None

    if dist <= 0:
      return None
    return camera_speed_cap(limit, dist)

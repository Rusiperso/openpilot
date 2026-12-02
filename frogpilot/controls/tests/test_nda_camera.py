import json
import math

from openpilot.common.conversions import Conversions as CV
from openpilot.frogpilot.controls.lib.nda_camera import NdaCameraLimit, camera_speed_cap, CTRL_END_S, DECEL_RATE


def make(tmp_path, t, **kw):
  p = tmp_path / "cam.json"
  p.write_text(json.dumps({"t": t, "type": 1, "limit": 80, "dist": 500, **kw}))
  return NdaCameraLimit(str(p), clock=lambda: 100.)


class TestNdaCamera:
  def test_matches_carrot_formula(self):
    # carrot: safe_dist = v_lim * CtrlEnd; v^2 = v_lim^2 + 2 * decel * (dist - safe_dist)
    v_lim = 80 * CV.KPH_TO_MS
    dist = 600.
    expected = math.sqrt(v_lim ** 2 + 2 * DECEL_RATE * (dist - v_lim * CTRL_END_S))
    assert abs(camera_speed_cap(80, dist) - expected) < 1e-9

  def test_inside_safe_distance_is_limit(self):
    assert abs(camera_speed_cap(80, 100) - 80 * CV.KPH_TO_MS) < 1e-9

  def test_cap_grows_with_distance(self):
    assert camera_speed_cap(80, 1500) > camera_speed_cap(80, 600) > camera_speed_cap(80, 300)

  def test_valid(self, tmp_path):
    assert make(tmp_path, 99.5).get_cap() > 80 * CV.KPH_TO_MS

  def test_section_holds_limit(self, tmp_path):
    cap = make(tmp_path, 99.5, type=4, block_type=2, block_dist=900, dist=900).get_cap()
    assert abs(cap - 80 * CV.KPH_TO_MS) < 1e-9

  def test_stale(self, tmp_path):
    assert make(tmp_path, 90.).get_cap() is None

  def test_rejects_bad_data(self, tmp_path):
    assert make(tmp_path, 99.5, type=99).get_cap() is None
    assert make(tmp_path, 99.5, limit=0).get_cap() is None
    assert make(tmp_path, 99.5, limit=20).get_cap() is None
    assert make(tmp_path, 99.5, dist=0).get_cap() is None

  def test_missing_file(self, tmp_path):
    assert NdaCameraLimit(str(tmp_path / "none.json")).get_cap() is None

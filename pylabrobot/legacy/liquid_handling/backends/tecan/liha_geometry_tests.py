"""LiHa positions against the EVOware run logs and the 2026-11-24 deck."""

import json
import unittest
from pathlib import Path
from typing import Dict, List, Tuple

from pylabrobot.legacy.liquid_handling.backends.tecan import evoware_config, liha
from pylabrobot.legacy.liquid_handling.backends.tecan.deck_geometry import DeckGeometry
from pylabrobot.legacy.liquid_handling.backends.tecan.liha import LihaGeometry, LihaSite
from pylabrobot.legacy.liquid_handling.backends.tecan.liha_tests import DITI_WASTE, WASH_WASTE
from pylabrobot.legacy.liquid_handling.backends.tecan.mca_tests import _TipDiameter
from pylabrobot.resources.tecan.tecan_decks import EVO200Deck
from pylabrobot.resources.tecan.tip_carriers import MCA96_Carrier_4_pos
from pylabrobot.resources.tecan.tip_racks import DiTi_1000ul_LiHa
from pylabrobot.resources.tecan.wash import DiTi_Waste_3_Trough_Wash, add_100ml_troughs

HERE = Path(__file__).parent / "test_data"
LIHA_MACHINE = "[LihaMachine]\nTipCount=8\nTipOffset={}\nDilutorVolume=1000\nDiluterSteps=3000\nWashMaxSpeed=600\n"

# Logs whose steps differ from the computed positions, with the reason and the checks it affects.
# The test fails on a mismatch in any other log or check, and on a listed log that no longer differs.
NOT_THE_RACK = "the last PAA before the action is at the wash/park position, not the labware"
PLATE_1814 = "plate z_start 1814 in use; snapshots by timestamp say 1821 (z +7)"
EXPECTED_MISMATCHES: Dict[str, Tuple[str, Tuple[str, ...]]] = {
  "EVO_20240919_140227.LOG": (
    "the PAA before the dispense is at the wash station (X -15)",
    ("x", "y"),
  ),
  "EVO_20240920_104306.LOG": (
    "Carrier.cfg saved 3 min before the run (10:40); AGT 700 vs 710",
    ("agt",),
  ),
  "EVO_20240920_105654.LOG": ("Carrier.cfg saved at 10:40; AGT 700 vs 710", ("agt",)),
  "EVO_20251028_120510.LOG": (NOT_THE_RACK, ("x", "y")),
  "EVO_20251105_142711.LOG": (NOT_THE_RACK, ("x", "y")),
  "EVO_20251106_114000.LOG": (NOT_THE_RACK, ("x", "y")),
  "EVO_20260409_122520.LOG": (NOT_THE_RACK, ("x", "y")),
  "EVO_20260408_140631.LOG": (
    "trough definition being edited (saved as 1/1/1, then 8/1/1, within minutes); only tip 1 moved",
    ("x", "stl", "sml"),
  ),
  "EVO_20260408_141156.LOG": ("trough definition being edited", ("x",)),
  "EVO_20260408_141842.LOG": ("trough definition being edited", ("x",)),
  # These runs used z_start 1814 for 96 Well TecanExtractionPlate, a value that appears in the
  # AuditTrail Carrier.cfg snapshots only from 2026-06-16 on; the snapshots in force by timestamp
  # (2026-04-08/09) have 1821. Snapshot times do not show when a definition took effect.
  "EVO_20260409_111830.LOG": (PLATE_1814, ("stl", "sml")),
  "EVO_20260409_115221.LOG": (PLATE_1814, ("stl", "sml")),
  "EVO_20260409_120340.LOG": (PLATE_1814, ("stl", "sml")),
}


def case_geometry(case) -> Tuple[LihaGeometry, LihaSite]:
  text = "\n".join(case["config_records"])
  config = evoware_config.parse_carrier_cfg(text)
  evoware_config.parse_evoware_inf(LIHA_MACHINE.format(case["tip_offset"]), config)
  carrier = config.carriers_by_id[case["carrier_id"]].name
  site = LihaSite(case["grid"], case["site"] - 1, carrier, case["labware"])
  return LihaGeometry(config, case["z_range"] or 2100), site


# "Trough 100ml": EVOware spread the tips (Y spacing 180 around the reservoir's centre). The
# operator's rule (2026-12-12) keeps the centre at the minimum spacing (90), tips 4 and 5 on the
# middle. ``as_operator_rule`` turns a logged step into that rule; the heights are EVOware's.
TROUGH_100ML = "Trough 100ml"


def as_operator_rule(case) -> dict:
  """A logged Trough 100ml step as the operator's rule gives it (other cases unchanged)."""
  if case["labware"] != TROUGH_100ML:
    return case
  case = dict(case)
  x, y, ys, *z = case["paa"]
  n = case["n_tips"]
  centre2 = 2 * y + (n - 1) * ys  # twice the centre Y of the tips used (exact)
  y_new = (centre2 - (n - 1) * liha.MIN_Y_SPACING) // 2
  case["paa"] = [x, y_new, liha.MIN_Y_SPACING] + z
  return case


def check_case(case) -> List[Tuple[str, object, object]]:
  """(check, computed, logged) for every check that applies to this case."""
  geo, site = case_geometry(case)
  if case["labware"] in liha.UNSUPPORTED_LABWARE:
    return []
  case = as_operator_rule(case)
  out: List[Tuple[str, object, object]] = []
  pos = geo.tips(site, case["column"], case["first_row"], case["first_tip"])
  x, y, ys = case["paa"][:3]
  out += [("x", pos.x, x), ("y", pos.y, y)]
  if case["n_tips"] > 1:  # a single tip keeps whatever spacing was set before
    out.append(("ys", pos.y_spacing, ys))
  if case["verb"] == "fetch DiTis" and "agt" in case and case["diti"] is None:
    fetch = geo.diti_fetch(site, case["column"], case["first_row"], case["first_tip"])
    out.append(("agt", (fetch.z_start, fetch.search_dist), tuple(case["agt"][1:3])))
  if case["verb"] in ("aspirate", "mix", "dispense") and case["diti"] is not None:
    tips = range(case["first_tip"] - 1, case["first_tip"] - 1 + case["n_tips"])
    for code, height in (("stl", "z_start"), ("sml", "z_max")):
      if code in case:
        want = geo.z(site, height, case["diti"])
        out.append((code, want, tuple(case[code][t] for t in tips if t < len(case[code]))))
  return out


def matches(check, computed, logged) -> bool:
  if check in ("stl", "sml"):
    return all(v == computed for v in logged)
  return bool(computed == logged)


class GoldenEvowareTests(unittest.TestCase):
  def test_positions_match_evoware_logs(self):
    cases = json.loads((HERE / "liha_logs/geometry_cases.json").read_text())["cases"]
    self.assertGreater(len(cases), 450)
    counts = {"x": 0, "y": 0, "ys": 0, "agt": 0, "stl": 0, "sml": 0}
    agree = dict(counts)
    unexpected, explained = {}, set()
    for case in cases:
      for check, computed, logged in check_case(case):
        counts[check] += 1
        if matches(check, computed, logged):
          agree[check] += 1
          continue
        reason = EXPECTED_MISMATCHES.get(case["log"])
        if reason and check in reason[1]:
          explained.add(case["log"])
        else:
          key = (case["log"], case["verb"], case["labware"], case["column"], check)
          unexpected[key] = (computed, logged)
    self.assertEqual(unexpected, {}, "positions differing from EVOware")
    self.assertEqual(sorted(set(EXPECTED_MISMATCHES) - explained), [], "listed logs that now match")
    # Coverage, and agreement over all cases including the explained ones.
    self.assertGreater(counts["x"], 450)
    self.assertGreater(counts["agt"], 150)
    self.assertGreater(counts["stl"], 80)
    for check in ("x", "y", "ys", "agt"):
      self.assertGreater(agree[check] / counts[check], 0.97, check)

  def test_trough_100ml_follows_the_operator_rule(self):
    """No spreading: 8 tips at spacing 90, tips 4 and 5 on the reservoir's middle (where EVOware
    centred its spread tips); heights as EVOware logged them (with the site's own 10 mm)."""
    cases = json.loads((HERE / "liha_logs/geometry_cases.json").read_text())["cases"]
    logged = [c for c in cases if c["labware"] == TROUGH_100ML and c["paa"][2] == 180]
    self.assertGreaterEqual(len(logged), 5)
    for case in logged:
      with self.subTest(case["log"]):
        geo, site = case_geometry(case)
        pos = geo.tips(site, case["column"], case["first_row"], case["first_tip"])
        x, y, ys = case["paa"][:3]
        self.assertEqual((pos.x, pos.y_spacing), (x, 90))
        # the middle between tips 4 and 5 is the centre of EVOware's spread
        self.assertEqual(pos.y + 3.5 * 90, y + 3.5 * ys)
        if case["diti"] is not None:
          diti = case["diti"]
          self.assertEqual(geo.z(site, "z_start", diti), case["stl"][0])
          self.assertEqual(geo.z(site, "z_max", diti), case["sml"][0])
          self.assertEqual(geo.z(site, "z_travel", diti), case["paa"][3])
    # The carrier's three reservoir sites (EVOware sites 4, 5, 6; site Y -14, 860, 1734, carrier Y
    # 145, middle of the rows 411 into the labware): tips 4 and 5 meet on the middle.
    geo, _ = case_geometry(logged[0])
    tip1 = []
    for evoware_site in (4, 5, 6):
      site = LihaSite(1, evoware_site - 1, "DiTi Waste 3 Trough + Wash", TROUGH_100ML)
      tip1.append(geo.tips(site).y)
    self.assertEqual([y + 315 for y in tip1], [-14 + 411 - 145, 860 + 411 - 145, 1734 + 411 - 145])
    # Tip 1 is behind Y 0 over the rear reservoir (site 4). That is within reach: the LiHa fetched
    # DiTis at Y -348 from the rear site of grid 46 (2026-11-23). No EVOware log uses site 4.
    self.assertEqual(tip1, [-63, 811, 1685])

  def test_chute_drop_matches_every_logged_drop(self):
    drops = json.loads((HERE / "liha_logs/diti_waste_drops.json").read_text())["drops"]
    geo = cfg_geometry()
    pos = geo.diti_waste(DITI_WASTE)
    for drop in drops:
      x, y, ys, *z = [int(v) for v in drop["paa"][3:].split(",")]
      mask = int(drop["ast"][3:].split(",")[0])
      if "expected_mismatch" in drop:
        self.assertNotEqual(y, pos.y, drop["log"])
        continue
      self.assertEqual((x, y, ys), (pos.x, pos.y, pos.y_spacing), drop["log"])
      for tip, value in enumerate(z):
        dropping = bool(mask & (1 << tip))
        self.assertEqual(value, liha.DITI_WASTE_Z if dropping else geo.z_range, drop["log"])
    self.assertEqual(sum(d["count"] for d in drops if "expected_mismatch" not in d), 121)


def cfg_geometry() -> LihaGeometry:
  """Positions from the instrument's Carrier.cfg and evoware.inf."""
  config = evoware_config.load(HERE / "evoware")
  return LihaGeometry(config, 2100)


def plr_geometry() -> LihaGeometry:
  """Positions from the PLR test deck built with the instrument's labware."""
  from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_liha_backend_tests import (
    validation_deck,
  )

  deck = validation_deck()[0]
  return LihaGeometry(DeckGeometry(deck, {}), 2100, cfg_geometry().machine)


class Deck20261124Tests(_TipDiameter):
  """The test deck, built from PLR resources: plain "DiTi 1000ul LiHa" at grid 46, site 1
  (EVOware site index 0) of the MCA96 Carrier 4 pos, DiTi waste chute at grid 1."""

  def setUp(self):
    super().setUp()
    self.geo = plr_geometry()
    self.rack = LihaSite(46, 0, "MCA96 Carrier 4 pos", "DiTi 1000ul LiHa")

  def test_tip_box_positions(self):
    fetch = self.geo.diti_fetch(self.rack)
    self.assertEqual(fetch.position, liha.Position(11347, -348, 90))
    self.assertEqual((fetch.z_start, fetch.search_dist), (783, 210))
    self.assertEqual(self.geo.tips(self.rack, column=12).x, 11347 + 990)
    self.assertEqual(self.geo.tips(self.rack, row=8, tip=8).y, -348)
    self.assertEqual(self.geo.tips(self.rack, row=2, tip=1).y, -348 + 90)

  def test_tip_box_y_is_within_the_liha_y_range(self):
    # LiHa Y limits from the EVOware logs: RPY7 -902 (displacement), RPY4 10 (init offset),
    # RPY5 2825 (range); lower limit = displacement - offset + 10 (manual 3.7.2).
    lower, upper = -902 - 10 + 10, 2825
    for row in (1, 8):
      y = self.geo.tips(self.rack, row=row, tip=1).y
      self.assertTrue(lower <= y <= upper, y)

  def test_troughs_and_chute(self):
    trough = LihaSite(15, 2, "MP 3Pos", "Trough 300ml MCA96")  # grid 15, site 3 (front)
    pos = self.geo.tips(trough, column=1)
    self.assertEqual(pos.y_spacing, 96)
    self.assertEqual(pos.x, 250 * 14 + 55 + 128 - 120)
    self.assertEqual(self.geo.tips(trough, column=12).x - pos.x, 1035)
    self.assertEqual(self.geo.diti_waste(DITI_WASTE), liha.Position(126, 2810, 90))
    self.assertEqual(self.geo.z(trough, "z_start", "DiTi 1000ul LiHa"), 2100 + 625 - 1791 + 326)

  def test_wash_waste_unchanged(self):
    self.assertEqual(self.geo.xy(WASH_WASTE), liha.Position(-18, 748, 90))
    self.assertEqual(self.geo.z(WASH_WASTE, "z_travel"), 690)

  def test_invalid_wells_and_tips(self):
    with self.assertRaises(ValueError):
      self.geo.tips(self.rack, column=13)
    with self.assertRaises(ValueError):
      self.geo.tips(self.rack, row=9)
    with self.assertRaises(ValueError):
      self.geo.tips(self.rack, tip=9)
    with self.assertRaises(ValueError):
      self.geo.z(self.rack, "z_bottom")
    with self.assertRaises(ValueError):
      self.geo.diti_fetch(LihaSite(15, 2, "MP 3Pos", "Trough 300ml MCA96"))


class Deck20261124CfgTests(Deck20261124Tests):
  """The same positions from the instrument's Carrier.cfg."""

  def setUp(self):
    super().setUp()
    self.geo = cfg_geometry()


class PlrDeckEqualsCarrierCfgTests(_TipDiameter):
  """Every LiHa position on the PLR test deck equals the one from the instrument's Carrier.cfg."""

  def test_positions_and_heights(self):
    plr, cfg = plr_geometry(), cfg_geometry()
    sites = [
      LihaSite(46, 0, "MCA96 Carrier 4 pos", "DiTi 1000ul LiHa"),
      LihaSite(15, 2, "MP 3Pos", "Trough 300ml MCA96"),
      LihaSite(21, 2, "MP 3Pos", "96 Well DeepWell"),
      WASH_WASTE,
    ]
    for site in sites:
      with self.subTest(site=site):
        columns = LihaGeometry.columns(cfg._parts(site)[2])
        for column in (1, columns):
          self.assertEqual(plr.tips(site, column=column), cfg.tips(site, column=column))
        for which in liha.HEIGHTS:
          if cfg._parts(site)[2].z_travel is None and which == "z_travel":
            continue
          self.assertEqual(plr.z(site, which), cfg.z(site, which))
          self.assertEqual(
            plr.z(site, which, "DiTi 1000ul LiHa"), cfg.z(site, which, "DiTi 1000ul LiHa")
          )
    self.assertEqual(plr.diti_fetch(sites[0], 12), cfg.diti_fetch(sites[0], 12))
    self.assertEqual(plr.diti_waste(DITI_WASTE), cfg.diti_waste(DITI_WASTE))


class Trough100mlTests(_TipDiameter):
  """The three 100 ml reservoirs as taught on the robot (2026-12-17)."""

  DITI = "DiTi 1000ul LiHa"

  def setUp(self):
    super().setUp()
    deck = EVO200Deck()
    deck.get_resource("wash_station").unassign()
    carrier = DiTi_Waste_3_Trough_Wash("wash_carrier")
    deck.assign_child_resource(carrier, rails=1)
    tips = MCA96_Carrier_4_pos("tips")
    deck.assign_child_resource(tips, rails=46)
    tips[3] = DiTi_1000ul_LiHa("rack")
    add_100ml_troughs(carrier)
    self.geo = LihaGeometry(DeckGeometry(deck, {}), 2100, cfg_geometry().machine)

  @staticmethod
  def site(evoware_site):
    return LihaSite(1, evoware_site - 1, "DiTi Waste 3 Trough + Wash", TROUGH_100ML)

  def test_taught_positions(self):
    for evoware_site, y in ((4, -30), (5, 811), (6, 1705)):
      self.assertEqual(self.geo.tips(self.site(evoware_site)), liha.Position(260, y, 90))

  def test_heights(self):
    """With 1000 ul DiTis at Z 623 the operator measured 10 mm to the bottom."""
    for evoware_site in (4, 5, 6):
      site = self.site(evoware_site)
      heights = [self.geo.z(site, h, self.DITI) for h in liha.HEIGHTS]
      self.assertEqual(heights, [1476, 1425, 1336, 523])
      self.assertEqual(self.geo.lowest(site, self.DITI), 623)

  def test_the_tips_stay_above_the_bottom(self):
    from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_backend import EVOBackend

    lc = EVOBackend().liquid_classes.liha("Water free dispense", 100)
    args = (self.geo, lc, self.site(5), 1, 1, list(range(1, 9)), 100, self.DITI, [0] * 8)
    search = liha.plan_aspirate(*args).search.commands
    self.assertEqual([p for c, p in search if c == "SML"], [[623] * 8])
    with self.assertRaisesRegex(ValueError, "below the lowest Z 623"):
      liha.plan_aspirate(*args, surface=[630] * 8)
    liha.plan_aspirate(*args, surface=[700] * 8)

  def test_other_labware_has_no_clearance(self):
    geo = plr_geometry()
    site = LihaSite(15, 2, "MP 3Pos", "Trough 300ml MCA96")
    self.assertEqual(geo.lowest(site, self.DITI), geo.z(site, "z_max", self.DITI))


if __name__ == "__main__":
  unittest.main()

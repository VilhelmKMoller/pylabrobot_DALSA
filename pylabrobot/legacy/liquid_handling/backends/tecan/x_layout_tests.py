import unittest

from pylabrobot.resources.tecan.tecan_decks import EVO100_SIZE_X, EVO150_SIZE_X, EVO200_SIZE_X

from .x_layout import (
  EVO_ARMS,
  EVO_SEPARATIONS,
  LIHA_PARK_X,
  evo_size_from_roma_range,
  park_x_targets,
)

# Firmware X ranges (RPX5 / RPA5) from EVOware logs of the four EVOs, and the EVO 100 of PLR #1713.
OURS = {"roma": 17288, "mca": 15371}
LHA_013 = {"roma": 17296, "mca": 14547}
EVO100_ROMA = 7523


class ParkXTargetsTests(unittest.TestCase):
  def assert_separated(self, targets):
    xs = [LIHA_PARK_X, targets.get("mca"), targets.get("roma")]
    present = [(x, i) for i, x in enumerate(xs) if x is not None]
    for (left, i), (right, j) in zip(present, present[1:]):
      self.assertGreaterEqual(right - left, sum(EVO_SEPARATIONS[i:j]), targets)
    for spec in EVO_ARMS:
      if spec.name in targets:
        self.assertTrue(spec.minimum <= targets[spec.name] <= spec.maximum, targets)

  def test_ours_mca_is_kept_the_measured_separation_from_the_roma(self):
    # range - 1500 for both (PLR #1713) would leave 1917 between them, inside the measured 2440.
    targets = park_x_targets(OURS["roma"], OURS["mca"])
    self.assertEqual(targets, {"roma": 15788, "mca": 15788 - 2440})
    self.assert_separated(targets)

  def test_lha_013_mca_parks_short_of_its_own_range(self):
    targets = park_x_targets(LHA_013["roma"], LHA_013["mca"])
    self.assertEqual(targets, {"roma": 15796, "mca": 13047})
    self.assert_separated(targets)

  def test_evo100_roma_only_matches_plr_1713_hardware_result(self):
    self.assertEqual(park_x_targets(EVO100_ROMA, None), {"roma": 6023})

  def test_mca_without_roma(self):
    targets = park_x_targets(None, OURS["mca"])
    self.assertEqual(targets, {"mca": 13871})
    self.assert_separated(targets)

  def test_no_arm_no_target(self):
    self.assertEqual(park_x_targets(None, None), {})

  def test_park_is_never_past_the_permitted_maximum(self):
    targets = park_x_targets(30000, None, margin=0)
    self.assertEqual(targets, {"roma": 17280})

  def test_refuses_when_the_arms_do_not_fit(self):
    with self.assertRaises(ValueError):
      park_x_targets(5000, 15371)  # RoMa 3500 is below its permitted minimum
    with self.assertRaises(ValueError):
      park_x_targets(None, 3000)  # MCA 1500 is within 2200 of the LiHa park

  def test_ranges_must_be_integers(self):
    with self.assertRaises(ValueError):
      park_x_targets(17288.0, None)  # type: ignore[arg-type]


class EvoSizeTests(unittest.TestCase):
  def test_logged_instruments(self):
    for roma_range in (17277, 17283, 17288, 17296):
      self.assertEqual(evo_size_from_roma_range(roma_range), EVO200_SIZE_X)
    self.assertEqual(evo_size_from_roma_range(EVO100_ROMA), EVO100_SIZE_X)

  def test_evo150_predicted(self):
    self.assertEqual(evo_size_from_roma_range(EVO150_SIZE_X * 10 - 1865), EVO150_SIZE_X)

  def test_unknown_range(self):
    self.assertIsNone(evo_size_from_roma_range(13000))

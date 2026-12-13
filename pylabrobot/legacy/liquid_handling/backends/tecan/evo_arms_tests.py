"""Arm detection by firmware identification, envelopes and the rail layout (evo_arms)."""

import unittest
from unittest.mock import AsyncMock

from pylabrobot.legacy.liquid_handling.backends.tecan import evo_arms
from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_backend import EVOArm, EVOBackend
from pylabrobot.legacy.liquid_handling.backends.tecan.errors import TecanError
from pylabrobot.legacy.liquid_handling.backends.tecan.evo_arms import ArmKind
from pylabrobot.resources import EVO200Deck

# Firmware identifications and machine ranges from EVOware logs (reference EVOs, 2025/2026).
LHA015 = {  # two fixed-tip LiHas and a RoMa (2025-03)
  "C5": ("LIHACU-V1.60-02/2010", {"RPX": [14538], "RPY": [2851, 2851], "RPZ": [2100] * 8}),
  "C7": ("LIHACU-V1.60-02/2010", {"RPX": [15864], "RPY": [2861, 2861], "RPZ": [2100] * 8}),
  "C1": ("ROMACU-V2.21-09/2007", {"RPX": [17284], "RPY": [3254], "RPZ": [2539], "RPR": [2746],
                                   "RPG": [1390]}),
}
LHA016 = {
  "C5": ("LIHACU-V1.60-02/2010", {"RPX": [13559], "RPY": [2825, 2825], "RPZ": [2100] * 8}),
  "W1": ("MCA-V1.21-04/2012", {"RPA": [15371, 2942, 2370, 1284]}),
  "C1": ("ROMACU-V2.21-09/2007", {"RPX": [17288], "RPY": [3222], "RPZ": [2540], "RPR": [2740],
                                   "RPG": [1390]}),
}
PNP_AT_W1 = {  # a PnP where LHA-016 has its MCA (seen in LHA-013's EVOware logs)
  "C5": LHA015["C5"],
  "W1": ("PNPCU-V2.10-02/2010", {"RPX": [16000], "RPY": [3000], "RPZ": [1500], "RPG": [900]}),
  "C1": LHA015["C1"],
}


def instrument(arms, unanswered=()):
  async def send(module, command, params=None, **kwargs):
    if module in unanswered:
      return {"data": []}
    if module not in arms:
      raise TecanError("Device not implemented", module, 5)
    firmware, ranges = arms[module]
    if command == "RFV":
      return {"data": [firmware]}
    if command == "RNT":
      return {"data": [8]}
    if command in ranges and params == [5]:
      return {"data": ranges[command]}
    return {"data": []}

  return send


class DiscoveryTests(unittest.IsolatedAsyncioTestCase):
  async def test_lha015_two_lihas_and_roma(self):
    arms = await evo_arms.discover_arms(instrument(LHA015))
    self.assertEqual([(a.module, a.kind) for a in arms],
                     [("C5", ArmKind.LIHA), ("C7", ArmKind.LIHA), ("C1", ArmKind.ROMA)])

  async def test_pnp_at_w1_is_not_an_mca(self):
    arms = await evo_arms.discover_arms(instrument(PNP_AT_W1))
    self.assertIn(("W1", ArmKind.PNP), [(a.module, a.kind) for a in arms])

  async def test_second_addresses_are_not_arms(self):
    # as read on LHA-015 on 2026-12-12: C2, C6, C8 answer exactly like C1, C5, C7
    cfg = dict(LHA015, C2=LHA015["C1"], C6=LHA015["C5"], C8=LHA015["C7"])
    arms = await evo_arms.discover_arms(instrument(cfg))
    self.assertEqual([a.module for a in arms], ["C5", "C7", "C1"])

  async def test_second_roma_at_c3(self):
    second = (LHA015["C1"][0], dict(LHA015["C1"][1], RPX=[15000]))
    arms = await evo_arms.discover_arms(instrument(dict(LHA015, C3=second)))
    self.assertEqual([a.module for a in arms], ["C5", "C7", "C1", "C3"])

  async def test_c3_repeating_c1_is_an_alias(self):
    arms = await evo_arms.discover_arms(instrument(dict(LHA015, C3=LHA015["C1"])))
    self.assertEqual([a.module for a in arms], ["C5", "C7", "C1"])

  async def test_extra_address_without_identification_is_not_an_arm(self):
    arms = await evo_arms.discover_arms(instrument(LHA015, unanswered=("C3", "W3")))
    self.assertEqual([a.module for a in arms], ["C5", "C7", "C1"])

  def test_classify(self):
    self.assertEqual(evo_arms.classify("MCA-V1.21-04/2012"), ArmKind.MCA)
    self.assertEqual(evo_arms.classify("ZAAP-AIRLIHA"), ArmKind.UNKNOWN)
    self.assertIsNone(evo_arms.classify(""))


class EnvelopeTests(unittest.IsolatedAsyncioTestCase):
  async def test_envelopes_and_lha015_layout(self):
    send = instrument(LHA015)
    envs = await evo_arms.read_envelopes(send, await evo_arms.discover_arms(send))
    roma = envs[-1]
    self.assertEqual((roma.x, roma.y, roma.z, roma.r, roma.g), (17284, 3254, 2539, 2746, 1390))
    self.assertEqual((envs[0].y, envs[0].channels), (2851, 8))
    layout = evo_arms.rail_layout(envs)
    self.assertEqual([s.name for s in layout.specs], ["liha", "liha2", "roma"])
    self.assertEqual(layout.contact, (1326, 1420))
    self.assertEqual(layout.separations, (1926, 2020))
    self.assertEqual([(s.minimum, s.maximum) for s in layout.specs],
                     [(0, 14538), (1926, 15864), (3946, 17284)])

  async def test_lha016_measured_separations_replace_the_margin(self):
    send = instrument(LHA016)
    envs = await evo_arms.read_envelopes(send, await evo_arms.discover_arms(send))
    self.assertEqual(envs[1].kind, ArmKind.MCA)
    layout = evo_arms.rail_layout(envs, measured={("C5", "W1"): 2200, ("W1", "C1"): 2440})
    self.assertEqual(layout.contact, (1812, 1917))
    self.assertEqual(layout.separations, (2200, 2440))
    evo_arms.planner_from_envelopes(envs)  # builds

  def test_measured_below_contact_is_refused(self):
    envs = [evo_arms.ArmEnvelope("C5", ArmKind.LIHA, 13559),
            evo_arms.ArmEnvelope("C1", ArmKind.ROMA, 17288)]
    with self.assertRaisesRegex(ValueError, "below"):
      evo_arms.rail_layout(envs, measured={("C5", "C1"): 3000})


class BackendDetectionTests(unittest.IsolatedAsyncioTestCase):
  def setUp(self):
    EVOArm._pos_cache.clear()

  def backend(self, arms, **kwargs):
    b = EVOBackend(diti_count=0, liha_dilutor_volume=500, **kwargs)
    b.io.setup = AsyncMock()
    b.send_command = AsyncMock(side_effect=instrument(arms))
    b.set_deck(EVO200Deck())
    return b

  async def test_unknown_arm_refused_before_motion(self):
    cfg = dict(LHA015, W1=("ZAAP-X", {}))
    b = self.backend(cfg, liha2_flush_position=(9295, 1031, 1200))
    with self.assertRaisesRegex(ValueError, "unknown kind"):
      await b.setup()
    self.assertEqual({c.kwargs.get("command") for c in b.send_command.await_args_list}, {"RFV"})

  async def test_pnp_at_w1_gets_no_mca_commands(self):
    b = self.backend(PNP_AT_W1)
    await b.setup(skip_initialization=True)
    self.assertFalse(b.mca_connected)
    self.assertTrue(b.pnp_connected)
    self.assertIn("W1", b.extra_arms)
    await b.setup_arm("W1")
    w1 = [c.kwargs.get("command") for c in b.send_command.await_args_list
          if (c.args[0] if c.args else c.kwargs.get("module")) == "W1"]
    self.assertNotIn("PIB", w1)

  async def test_second_liha_needs_its_flush_position(self):
    b = self.backend(dict(LHA015, C6=LHA015["C5"], C8=LHA015["C7"]))
    with self.assertRaisesRegex(ValueError, "C7"):
      await b.setup(force_initialization=True)
    self.assertFalse(any(c.kwargs.get("command") == "PIA" for c in b.send_command.await_args_list))

  async def test_arm_envelopes_read_only(self):
    b = self.backend(LHA015, liha2_flush_position=(9295, 1031, 1200))
    envs = await b.arm_envelopes()
    self.assertEqual([e.x for e in envs], [14538, 15864, 17284])
    commands = {c.kwargs.get("command") for c in b.send_command.await_args_list}
    self.assertTrue(commands <= {"RFV", "RPX", "RPY", "RPZ", "RPR", "RPG", "RNT"}, commands)


if __name__ == "__main__":
  unittest.main()

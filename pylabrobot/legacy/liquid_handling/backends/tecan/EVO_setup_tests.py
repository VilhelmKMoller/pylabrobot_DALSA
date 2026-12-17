"""Offline setup regressions: every USB operation is replaced before setup."""

import unittest
from unittest.mock import AsyncMock, call

from pylabrobot.legacy.liquid_handling import LiquidHandler
from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_backend import (
  EVOArm,
  EVOBackend,
  Mca,
)
from pylabrobot.legacy.liquid_handling.backends.tecan.errors import TecanError
from pylabrobot.resources import EVO200Deck


class EVOSetupTests(unittest.IsolatedAsyncioTestCase):
  def setUp(self):
    self.backend = EVOBackend(diti_count=8)
    self.backend.io.setup = AsyncMock()
    self.backend.io.stop = AsyncMock()
    self.backend.send_command = AsyncMock(return_value={"data": []})
    EVOArm._pos_cache.clear()

  def tearDown(self):
    EVOArm._pos_cache.clear()

  async def test_mca_setup_uses_backend_module_and_no_liha_axis_command(self):
    self.assertTrue(await self.backend.setup_arm(EVOBackend.MCA))
    self.assertEqual(self.backend.send_command.await_args_list, [
      call(EVOBackend.MCA, command="PIB"),
      call(EVOBackend.MCA, command="PIA", read_timeout=300),
    ])

  async def test_mca_parking_sends_operator_validated_sequence(self):
    # Operator visually validated this sequence during lh.setup() (operator_decisions.md); the
    # park X comes from x_layout.park_x_targets since 2026-12-09 (was 6000).
    await self.backend._park_mca(13348)
    self.assertEqual(self.backend.send_command.await_args_list, [
      call(EVOBackend.MCA, command="PIA"),
      call(EVOBackend.MCA, command="PAA", params=[13348, 1000, None]),
      call(EVOBackend.MCA, command="BMA", params=[0, 0, 0]),
    ])

  async def test_liha_setup_retains_initialization_and_x_release(self):
    self.assertTrue(await self.backend.setup_arm(EVOBackend.LIHA))
    self.assertEqual(self.backend.send_command.await_args_list, [
      call(EVOBackend.LIHA, command="PIA", read_timeout=300),
      call(EVOBackend.LIHA, command="BMX", params=[2]),
    ])

  async def test_setup_arm_propagates_fault_without_retry(self):
    fault = TecanError("injected initialization failure", "W1", 1)
    self.backend.send_command.side_effect = fault
    with self.assertRaises(TecanError):
      await self.backend.setup_arm(EVOBackend.MCA)
    self.assertEqual(self.backend.send_command.await_count, 1)

  async def test_setup_arm_propagates_timeout_without_retry(self):
    self.backend.send_command.side_effect = TimeoutError("injected timeout")
    with self.assertRaises(TimeoutError):
      await self.backend.setup_arm(EVOBackend.MCA)
    self.assertEqual(self.backend.send_command.await_count, 1)

  async def test_unimplemented_arm_returns_false(self):
    self.backend.send_command.side_effect = TecanError("not implemented", "W1", 5)
    self.assertFalse(await self.backend.setup_arm(EVOBackend.MCA))
    self.assertEqual(self.backend.send_command.await_count, 1)

  @staticmethod
  async def _reply(module, command, params=None, **kwargs):
    """Reports as on this EVO (EVOware log 2026-11-17): X ranges RoMa 17288, LiHa 13559, MCA
    15371."""
    if module == EVOBackend.LIHA2:  # no second LiHa on this EVO
      raise TecanError("Device not implemented", module, 5)
    if command == "RNT":
      return {"data": [8]}
    if command == "RPA":
      return {"data": [15371, 2942, 2370, 1284] if params == [5] else [6000, 1000, 2370, 690]}
    if command == "RPX":
      if params == [5]:
        return {"data": [17288 if module == "C1" else 13559]}
      return {"data": [9000 if module == "C1" else 45]}
    if command == "RPY":
      return {"data": [2825] * 8}
    if command == "RPZ":
      return {"data": [2100] * 8}
    return {"data": []}

  def _park_moves(self):
    return [c for c in self.backend.send_command.await_args_list
            if c.kwargs.get("command") in ("SAA", "PAA")]

  async def test_setup_parks_from_the_firmware_x_ranges(self):
    self.backend.send_command.side_effect = self._reply
    lh = LiquidHandler(backend=self.backend, deck=EVO200Deck())
    await lh.setup()
    moves = self._park_moves()
    roma = [c for c in moves if c.kwargs.get("command") == "SAA"]
    self.assertEqual(roma[0].kwargs["params"][1], 15788)  # 17288 - 1500
    self.assertIn(call(EVOBackend.MCA, command="PAA", params=[13348, 1000, None]), moves)
    # RoMa (rightmost) is parked before the MCA moves towards it.
    self.assertLess(moves.index(roma[0]),
                    moves.index(call(EVOBackend.MCA, command="PAA", params=[13348, 1000, None])))
    await lh.stop()

  async def test_setup_refuses_a_deck_of_another_evo_size_before_parking(self):
    from pylabrobot.resources import EVO150Deck

    self.backend.send_command.side_effect = self._reply
    lh = LiquidHandler(backend=self.backend, deck=EVO150Deck())
    with self.assertRaisesRegex(ValueError, "EVO"):
      await lh.setup()
    self.assertEqual(self._park_moves(), [])

  async def test_full_lh_setup_reaches_all_arms_and_flush(self):
    self.backend.send_command.side_effect = self._reply
    lh = LiquidHandler(backend=self.backend, deck=EVO200Deck())
    await lh.setup()
    self.assertTrue(lh.setup_finished)
    self.assertTrue(self.backend.liha_connected)
    self.assertTrue(self.backend.mca_connected)
    self.assertTrue(self.backend.roma_connected)
    self.assertIsInstance(self.backend.mca, Mca)
    self.assertEqual(self.backend.num_channels, 8)
    commands = self.backend.send_command.await_args_list
    for module in (EVOBackend.LIHA, EVOBackend.MCA, EVOBackend.ROMA):
      self.assertIn(call(module, command="PIA", read_timeout=300), commands)
    self.assertEqual(sum(c.args == ("W1",) and c.kwargs.get("command") == "PIA"
                         for c in commands), 2)  # setup_arm PIA + parking PIA
    self.assertTrue(any(c.kwargs.get("command") == "PID" for c in commands))
    mca = [c.kwargs.get("command") for c in commands if c.kwargs.get("module", c.args[0] if c.args else None) == "W1"]
    # MCA: setup_arm, parking, then head drive (plunger) initialization as in EVOware
    self.assertEqual(mca[mca.index("BMA") + 1:mca.index("BMA") + 9],
                     ["RPA", "RPA", "PAA", "PID", "ASH", "ASH", "SLP", "PPA"])
    await lh.stop()
    self.backend.io.stop.assert_awaited_once()

  # -- skip initialization when the arms report themselves initialized (REE) -----------------

  def _ree(self, liha="@@@@@@@@@@@", mca="@@@@@", roma="@@@@@"):
    """Replies as on this EVO, with REE per arm (None = arm not installed: error 5)."""
    ree = {EVOBackend.LIHA: liha, EVOBackend.MCA: mca, EVOBackend.ROMA: roma}
    self.backend.set_deck(EVO200Deck())

    async def reply(module, command, params=None, **kwargs):
      if command == "REE":
        if ree.get(module) is None:
          raise TecanError("Device not implemented", module, 5)
        return {"data": [ree[module]]}
      if command == "RFV" and module in ree and ree[module] is None:
        raise TecanError("Device not implemented", module, 5)
      return await self._reply(module, command, params)

    self.backend.send_command.side_effect = reply

  def _commands(self):
    return {c.kwargs.get("command") for c in self.backend.send_command.await_args_list}

  async def test_initialized_arms_are_not_initialized_again(self):
    # REE as EVOware logs it for a running EVO; liquid/tip errors stay in the register (I = 9).
    self._ree(liha="@@@IIIIIIII", roma="@@@@I")
    lh = LiquidHandler(backend=self.backend, deck=EVO200Deck())
    await lh.setup()
    self.assertTrue(self.backend.initialization_skipped)
    self.assertTrue(self._commands() <= {"REE", "RFV", "RNT", "RPX", "RPY", "RPZ"}, self._commands())
    self.assertTrue(self.backend.liha_connected and self.backend.mca_connected)
    self.assertTrue(self.backend.roma_connected)
    self.assertEqual(self.backend.num_channels, 8)

  async def test_an_uninitialized_arm_runs_the_full_initialization(self):
    for ree in ({"roma": "GGGGG"}, {"liha": "GGGGGGGGGGG"}, {"mca": "@@J@@"}, {"liha": "@@@A@@@@@@@"},
                {"roma": "@@@@?"}):
      with self.subTest(ree=ree):
        self.backend.send_command.reset_mock()
        self._ree(**ree)
        await self.backend.setup()
        self.assertFalse(self.backend.initialization_skipped)
        commands = self.backend.send_command.await_args_list
        for module in (EVOBackend.LIHA, EVOBackend.MCA, EVOBackend.ROMA):
          self.assertIn(call(module, command="PIA", read_timeout=300), commands)
        self.assertIn("PID", self._commands())

  async def test_mca_without_gripper(self):
    # LHA-012: G not installed, REE GGGEG after power-on and @@@E@ once initialized.
    for mca, skipped in (("@@@E@", True), ("GGGEG", False), ("@@E@@", False), ("@@@EG", False)):
      with self.subTest(mca=mca):
        self.backend.send_command.reset_mock()
        self._ree(mca=mca)
        await self.backend.setup()
        self.assertEqual(self.backend.initialization_skipped, skipped)

  async def test_force_initialization(self):
    self._ree()
    await self.backend.setup(force_initialization=True)
    self.assertFalse(self.backend.initialization_skipped)
    for module in (EVOBackend.LIHA, EVOBackend.MCA, EVOBackend.ROMA):
      self.assertIn(call(module, command="PIA", read_timeout=300), self.backend.send_command.await_args_list)

  async def test_absent_arm_does_not_prevent_skipping(self):
    self._ree(mca=None)
    await self.backend.setup()
    self.assertTrue(self.backend.initialization_skipped)
    self.assertFalse(self.backend.mca_connected)
    self.assertTrue(self.backend.liha_connected and self.backend.roma_connected)

  async def test_skip_and_force_together_are_refused(self):
    with self.assertRaises(ValueError):
      await self.backend.setup(skip_initialization=True, force_initialization=True)
    self.backend.send_command.assert_not_awaited()

  async def test_skip_initialization_sends_reports_only(self):
    async def reply(module, command, params=None, **kwargs):
      if command == "RNT":
        return {"data": [8]}
      if command in ("RPX", "RPY", "RPZ"):
        return {"data": [2100] * 8}
      if command == "RFV":  # firmware identification as on LHA-016 (LiHa, MCA96, RoMa)
        ids = {"C5": "LIHACU-V1.60-02/2010", "W1": "MCA-V1.21-04/2012",
               "C1": "ROMACU-V2.21-09/2007"}
        if module not in ids:
          raise TecanError("Device not implemented", module, 5)
        return {"data": [ids[module]]}
      return {"data": []}

    self.backend.send_command.side_effect = reply
    lh = LiquidHandler(backend=self.backend, deck=EVO200Deck())
    await lh.setup(skip_initialization=True)
    commands = {c.kwargs.get("command") for c in self.backend.send_command.await_args_list}
    self.assertTrue(commands <= {"RFV", "RNT", "RPX", "RPY", "RPZ"}, commands)
    self.assertTrue(self.backend.mca_connected and self.backend.head96_installed)
    self.assertEqual(len(lh.head96), 96)
    self.assertEqual(self.backend.num_channels, 8)


if __name__ == "__main__":
  unittest.main()

"""RoMa command sets: V2.00 (no window classes) and V2.20 or newer. Offline; no USB."""

import unittest
from unittest.mock import AsyncMock

from pylabrobot.legacy.liquid_handling.backends.tecan import evo_arms
from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_backend import EVOArm, EVOBackend, RoMa
from pylabrobot.legacy.liquid_handling.backends.tecan.errors import TecanError
from pylabrobot.resources import EVO150Deck

OLD, NEW = "ROMACU-V2.00-10/2003", "ROMACU-V2.21-09/2007"


class FirmwareVersionTests(unittest.TestCase):
  def test_version(self):
    self.assertEqual(evo_arms.firmware_version(OLD), (2, 0))
    self.assertEqual(evo_arms.firmware_version("LIHACU-V1.60-02/2010"), (1, 60))
    self.assertIsNone(evo_arms.firmware_version(""))

  def test_command_set(self):
    for firmware, classes in ((OLD, False), ("ROMACU-V2.10-01/2005", False),
                              ("ROMACU-V2.20-12/2005", True), (NEW, True), ("", True), (None, True)):
      self.assertEqual(evo_arms.roma_has_classes(firmware), classes, firmware)


class RomaCommandTests(unittest.IsolatedAsyncioTestCase):
  def setUp(self):
    EVOArm._pos_cache.clear()
    self.addCleanup(EVOArm._pos_cache.clear)

  def _backend(self, firmware, **kwargs):
    backend = EVOBackend(**kwargs)
    self.sent = []
    installed = {"C1": firmware, "C5": "LIHACU-V1.60-02/2010"}
    x = {"C1": 1257, "C5": -164}
    target = {}

    async def send(module, command, params=None, **kw):
      text = backend._assemble_command(module, command, params or [])[1:-1]
      if module not in installed:
        raise TecanError("Device not implemented", module, 5)
      if command[0] != "R":
        self.sent.append(text)
      # EVO-no-name, 2026-12-17: V2.00 answers the long SAA with error 3
      if firmware == OLD and module == "C1" and (
        command in ("AAC", "STW") or (command == "SAA" and len(params) > 7)
      ):
        raise TecanError("Invalid operand", module, 3)
      if command == "SAA":
        target[module] = params[1]
      elif command in ("AAA", "AAC"):
        x[module] = target[module]
      data = {"RFV": [installed[module]], "REE": ["GGGGG"], "RNT": [8], "RPZ": [2100] * 8,
              "RPY": [2832, 90]}.get(command, [])
      if command == "RPX":
        data = [{"C1": 11272, "C5": 9854}[module] if params == [5] else x[module]]
      return {"data": data}

    backend.send_command = send
    backend.io.setup = AsyncMock()
    backend.set_deck(EVO150Deck())
    return backend

  async def _commands(self, firmware):
    backend = self._backend(firmware)
    await backend.detect_arms()
    roma = RoMa(backend, "C1")
    await roma.set_fast_speed_x(10000)
    await roma.set_fast_speed_y(3500, 1000)
    await roma.set_gripper_params(100, 75)
    await roma.set_target_window_class(1, 0, 0, 0, 135, 0)
    await roma.set_vector_coordinate_position(1, 7801, 3167, 1233, 1800, None, 1, 1)
    await roma.action_move_vector_coordinate_position()
    return self.sent

  async def test_old_firmware_as_evoware(self):
    # EVOware on ROMACU-V2.00, LHA-013 EVO_20150623_093822.LOG
    self.assertEqual(await self._commands(OLD), [
      "C1SFX10000", "C1SFY3500,1000", "C1SGG100,75", "C1SAA1,7801,3167,1233,1800,,1", "C1AAA"])

  async def test_new_firmware_unchanged(self):
    self.assertEqual(await self._commands(NEW), [
      "C1SFX10000,", "C1SFY3500,1000", "C1SGG100,75,", "C1STW1,0,0,0,135,0",
      "C1SAA1,7801,3167,1233,1800,,1,0,1", "C1AAC"])

  async def test_setup_of_an_evo150_with_old_roma(self):
    backend = self._backend(OLD, liha_flush_position=(4545, 1031, 1200))
    await backend.setup()
    self.assertIn("C1SAA1,9772,2000,2464,1800,,1", self.sent)
    self.assertEqual(self.sent[self.sent.index("C1SAA1,9772,2000,2464,1800,,1") + 1], "C1AAA")
    self.assertEqual(self.sent[-1], "C5PAA4545,1031,90" + ",2100" * 8)


if __name__ == "__main__":
  unittest.main()

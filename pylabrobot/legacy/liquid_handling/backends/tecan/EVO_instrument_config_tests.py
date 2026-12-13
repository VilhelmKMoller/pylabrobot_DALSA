"""Offline: initialize() on EVOs of different configurations (no USB).

The configurations are the three EVO 200s whose EVOware start-up is logged:
- one 8-channel DiTi LiHa, MCA96 and RoMa, LiHa flushed at (45, 1031), Z 1200 (the default);
- one 8-channel DiTi LiHa with channel 8's dilutor out of service (EVOware ``BrokenTips``) and a
  RoMa, no MCA; EVOware flushes channels 1-7 at (3045, 1031), Z 630 (LHA-013, 2024-09-25);
- two 8-channel fixed-tip LiHas (C5, C7) and a RoMa, no MCA; EVOware initializes C5, C7, then the
  RoMa, re-initializes X right to left and flushes C7 at X 9295, then C5 at X 3295, both at
  Y 1031, Z 1200 (LHA-015, 2025-05-19).
"""

import unittest
from unittest.mock import AsyncMock, MagicMock, patch

from pylabrobot.legacy.liquid_handling.backends.tecan.EVO_backend import EVOArm, EVOBackend
from pylabrobot.legacy.liquid_handling.backends.tecan.errors import TecanError
from pylabrobot.resources import EVO200Deck


def _fake(installed, rds=None, pid_error=None):
  """send_command for an EVO 200 with the ``installed`` modules; records (module, command,
  params). ``pid_error``: the error code the LiHa PID returns."""
  sent = []

  async def send_command(module, command, params=None, **kwargs):
    sent.append((module, command, params))
    if module not in installed:
      raise TecanError("Device not implemented", module, 5)
    if command == "REE":
      return {"data": ["G" * 11 if module in ("C5", "C7") else "GGGGG"]}
    if command == "PID" and module in ("C5", "C7") and pid_error is not None:
      raise TecanError("Subdevice error", module, pid_error)
    if command == "RDS":
      return {"data": rds or [0] * 8}
    if command == "RNT":
      return {"data": [8]}
    if command == "RPX":
      if params == [5]:
        return {"data": [17288 if module == "C1" else 13559]}
      return {"data": [15788 if module == "C1" else -159]}  # RoMa parked (17288 - 1500)
    if command == "RPA":
      return {"data": [15371, 2942, 2370, 1284] if params == [5] else [6000, 1000, 2370, 690]}
    if command == "RPY":
      return {"data": [2825] * 8}
    if command == "RPZ":
      return {"data": [2100] * 8}
    return {"data": []}

  return send_command, sent


class InstrumentConfigTests(unittest.IsolatedAsyncioTestCase):
  def setUp(self):
    EVOArm._pos_cache.clear()

  def tearDown(self):
    EVOArm._pos_cache.clear()

  async def _setup(self, backend, installed, **fake):
    backend.send_command, sent = _fake(installed, **fake)
    backend.io.setup = AsyncMock()
    backend.set_deck(EVO200Deck())
    await backend.setup()
    return sent

  @staticmethod
  def _liha(sent, module="C5"):
    return [(c, p) for m, c, p in sent if m == module and c[0] != "R"]  # without reports

  async def test_default_flush_is_unchanged(self):
    sent = await self._setup(EVOBackend(diti_count=8), {"C5", "W1", "C1"})
    liha = self._liha(sent)
    i = liha.index(("PAA", [45, 1031, 90] + [1200] * 8))
    self.assertEqual(
      liha[i : i + 8],
      [
        ("PAA", [45, 1031, 90] + [1200] * 8),
        ("PID", [255]),
        ("PVL", [1] * 8),
        ("PPR", [100] * 8),
        ("PVL", [0] * 8),
        ("SEP", [1800] * 8),
        ("PPR", [-100] * 8),
        ("PAA", [45, 1031, 90] + [2100] * 8),
      ],
    )
    self.assertNotIn("C7", {m for m, c, p in sent if c != "REE" and c != "RFV"})

  async def test_broken_channel_is_left_out_and_raised(self):
    # LHA-013: EVOware PAA3045,1031,90,630 x7,2100; PVL1 x7 with tip 8 empty
    b = EVOBackend(diti_count=8, broken_channels=(7,), liha_flush_position=(3045, 1031, 630))
    sent = await self._setup(b, {"C5", "C1"})
    liha = self._liha(sent)
    i = liha.index(("PAA", [3045, 1031, 90] + [630] * 7 + [2100]))
    self.assertEqual(
      liha[i + 1 : i + 8],
      [
        ("PID", [127]),
        ("PVL", [1] * 7 + [None]),
        ("PPR", [100] * 7 + [None]),
        ("PVL", [0] * 7 + [None]),
        ("SEP", [1800] * 7 + [None]),
        ("PPR", [-100] * 7 + [None]),
        ("PAA", [3045, 1031, 90] + [2100] * 8),
      ],
    )
    self.assertFalse(b.mca_connected)

  async def test_second_liha_in_evoware_order(self):
    b = EVOBackend(liha_flush_position=(3295, 1031, 1200), liha2_flush_position=(9295, 1031, 1200))
    sent = await self._setup(b, {"C5", "C7", "C1"})
    self.assertTrue(b.liha2_connected)
    motion = [(m, c) for m, c, p in sent if c in ("PIA", "PIX", "PID")]
    self.assertEqual(
      motion,
      [
        ("C5", "PIA"),
        ("C7", "PIA"),
        ("C1", "PIA"),
        ("C1", "PIX"),
        ("C7", "PIX"),
        ("C5", "PIX"),
        ("C7", "PID"),
        ("C5", "PID"),
      ],
    )
    self.assertIn(("C7", "PAA", [9295, 1031, 90] + [1200] * 8), sent)
    self.assertIn(("C5", "PAA", [3295, 1031, 90] + [1200] * 8), sent)
    # both end raised at their flush X
    self.assertEqual(
      [p for m, c, p in sent if m == "C7" and c == "PAA"][-1], [9295, 1031, 90] + [2100] * 8
    )
    self.assertEqual(
      [p for m, c, p in sent if m == "C5" and c == "PAA"][-1], [3295, 1031, 90] + [2100] * 8
    )

  async def test_second_liha_without_flush_position_sends_only_reports(self):
    b = EVOBackend()
    b.send_command, sent = _fake({"C5", "C7", "C1"})
    b.io.setup = AsyncMock()
    b.set_deck(EVO200Deck())
    with self.assertRaises(ValueError):
      await b.setup()
    self.assertTrue(all(c in ("REE", "RFV") for m, c, p in sent), sent)

  async def test_second_liha_too_close_to_the_roma_park_is_refused_before_parking(self):
    b = EVOBackend(liha_flush_position=(3295, 1031, 1200), liha2_flush_position=(14000, 1031, 1200))
    b.send_command, sent = _fake({"C5", "C7", "C1"})
    b.io.setup = AsyncMock()
    b.set_deck(EVO200Deck())
    with self.assertRaisesRegex(ValueError, "RoMa park"):
      await b.setup()
    self.assertNotIn("SAA", [c for m, c, p in sent])
    self.assertNotIn("PIX", [c for m, c, p in sent])

  async def test_dilutor_error_names_the_failed_channels(self):
    b = EVOBackend(diti_count=8)
    with self.assertRaises(TecanError) as ctx:
      await self._setup(b, {"C5", "C1"}, pid_error=28, rds=[0, 0, 0, 0, 1, 0, 0, 1])
    self.assertEqual(ctx.exception.failed_channels, [4, 7])

  async def test_connect_without_initialization_detects_the_second_liha(self):
    b = EVOBackend()
    b.send_command, sent = _fake({"C5", "C7", "C1"})
    b.io.setup = AsyncMock()
    b.set_deck(EVO200Deck())
    await b.setup(skip_initialization=True)
    self.assertTrue(b.liha2_connected)
    self.assertFalse(b.mca_connected)
    self.assertTrue(all(c[0] == "R" for m, c, p in sent), sent)

  def test_flush_position_must_be_three_integers(self):
    with self.assertRaises(ValueError):
      EVOBackend(liha_flush_position=(45, 1031))  # type: ignore[arg-type]

  def test_serial_number_reaches_the_usb_layer(self):
    self.assertEqual(EVOBackend(serial_number="607000004").io._serial_number, "607000004")


class UsbSerialFilterTests(unittest.TestCase):
  def test_serial_number_is_read_from_the_device(self):
    from pylabrobot.io import usb as usb_io
    from pylabrobot.io.usb import USB

    if not usb_io.USE_USB:
      self.skipTest("libusb_package / pyusb not installed")

    def device(serial):
      d = MagicMock()
      d._serial_number = None  # pyusb fills this cache only when serial_number is read
      d.serial_number = serial
      return d

    a, b = device("1110009028"), device("607000004")
    usb = USB(
      human_readable_device_name="Tecan EVO",
      id_vendor=0x0C47,
      id_product=0x4000,
      serial_number="607000004",
    )
    with patch("pylabrobot.io.usb.libusb_package.find", return_value=[a, b]):
      self.assertEqual(usb.get_available_devices(), [b])


if __name__ == "__main__":
  unittest.main()

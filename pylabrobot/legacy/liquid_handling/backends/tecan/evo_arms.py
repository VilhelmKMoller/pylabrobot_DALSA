"""Which arms an EVO has, and their X/Y/Z envelopes: read-only firmware reports only.

Every arm answers at two addresses, an odd one and the next even one: C1/C2 is the same RoMa,
C5/C6 the same LiHa, C7/C8 the same second LiHa (read on LHA-013 and LHA-015, 2026-12-12: identical
identification, X range and position; EVOware logs show W1/W2 the same way). So arms are probed at
the odd addresses only: C1 RoMa, C3 a second RoMa, C5 LiHa, C7 second LiHa, W1 MCA96 or PnP.

The address does not fix the kind: W1 held a PnP on one EVO and an MCA96 on another. The kind is in
the arm's firmware identification (RFV): ``LIHACU-V1.60-02/2010``, ``ROMACU-V2.21-09/2007``,
``MCA-V1.21-04/2012``, ``PNPCU-V2.10-02/2010``. EVOware detects arms the same way at start-up.

Envelopes: every axis reports its machine range (RPX5 / RPY5 / RPZ5 / RPR5 / RPG5; the MCA RPA5,
all axes at once). All arms share one X frame (operator, 2026-11-19), and an arm's X range is its
travel with the arms to its right pushed to the right end. So, from left to right, the X ranges
grow, and the difference between neighbours is how close their X references get at contact:

  LHA-016: LiHa 13559, MCA 15371, RoMa 17288 -> 1812 and 1917 (measured safe: 2200 and 2440;
           the LiHa touched the MCA at about 1870)
  LHA-015: LiHa C5 14538, LiHa C7 15864, RoMa 17284 -> 1326 and 1420 (EVOware log 2025-03)
  LHA-013: LiHa 15870, RoMa 17295 -> 1425 (EVOware log 2026-07)

These firmware separations are contact values. ``planner_specs`` adds ``safety_margin`` (default
600 = 60 mm, more than the 388 / 523 the operator needed on LHA-016) unless a measured separation
is given for the pair.

Everything here only reads (RFV / RPx); it never moves an arm.
"""

import enum
import re
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from pylabrobot.legacy.liquid_handling.backends.tecan.errors import TecanError

from .x_layout import ArmSpec


class ArmKind(str, enum.Enum):
  LIHA = "LiHa"
  ROMA = "RoMa"
  MCA = "MCA"
  PNP = "PnP"
  UNKNOWN = "unknown"


# Firmware identification prefix (RFV, no parameter) -> kind. Air LiHas and the MCA384 have not
# been seen on our EVOs: they come out UNKNOWN and the backend refuses them before any motion.
FIRMWARE_PREFIXES: Tuple[Tuple[str, ArmKind], ...] = (
  ("LIHACU", ArmKind.LIHA),
  ("ROMACU", ArmKind.ROMA),
  ("PNPCU", ArmKind.PNP),
  ("MCA-", ArmKind.MCA),
)

# Addresses PLR has always treated as arms: present unless the firmware says "device not
# implemented" (error 5). Their kind comes from the firmware identification when it has one,
# else from this table (as before arm detection existed).
CORE_MODULES: Dict[str, ArmKind] = {
  "C5": ArmKind.LIHA,
  "C7": ArmKind.LIHA,
  "W1": ArmKind.MCA,
  "C1": ArmKind.ROMA,
}
# Further arm addresses: an arm only when its firmware identification names a known kind (a probe
# answered without one is not counted) and it is not a second address of an arm already found.
EXTRA_MODULES: Tuple[str, ...] = ("C3", "W3")
# Second addresses of the arms above (never probed as arms).
ALIAS_MODULES: Tuple[str, ...] = ("C2", "C4", "C6", "C8", "W2", "W4")

# EVOware's start-up order: LiHas, then MCA / PnP, then RoMas (PIA left to right).
_KIND_ORDER = {ArmKind.LIHA: 0, ArmKind.MCA: 1, ArmKind.PNP: 1, ArmKind.ROMA: 2, ArmKind.UNKNOWN: 3}

Send = Callable[..., Awaitable[Optional[Dict[str, Any]]]]


def classify(firmware: Optional[str]) -> Optional[ArmKind]:
  """The arm kind named by a firmware identification string, None when it names none
  (empty reply), UNKNOWN when it is a string of another device."""
  if not isinstance(firmware, str) or not firmware.strip():
    return None
  text = firmware.strip().upper()
  for prefix, kind in FIRMWARE_PREFIXES:
    if text.startswith(prefix):
      return kind
  return ArmKind.UNKNOWN


def firmware_version(firmware: Optional[str]) -> Optional[Tuple[int, int]]:
  """(major, minor) of a firmware identification, e.g. (2, 0) for ``ROMACU-V2.00-10/2003``; None
  when it names no version."""
  match = re.search(r"-V(\d+)\.(\d+)", firmware or "")
  return (int(match.group(1)), int(match.group(2))) if match else None


# RoMa firmware that has parameter and window classes: SAA with ParamClass and WindowClass, STW and
# AAC (RoMa CU manual 393 057 V1.20, document history). Older firmware (V2.00 on EVO-no-name, and on
# LHA-013 until 2015) answers the longer SAA with error 3; EVOware drives it with the 7-parameter SAA
# and AAA.
ROMA_CLASSES_SINCE = (2, 20)


def roma_has_classes(firmware: Optional[str]) -> bool:
  """Whether this RoMa firmware takes SAA's classes, STW and AAC. True when it names no version."""
  version = firmware_version(firmware)
  return version is None or version >= ROMA_CLASSES_SINCE


@dataclass(frozen=True)
class DiscoveredArm:
  module: str
  kind: ArmKind
  firmware: str = ""


def _first_string(resp: Optional[Dict[str, Any]]) -> str:
  data = (resp or {}).get("data") or []
  for value in data:
    if isinstance(value, str):
      return value
  return ""


async def discover_arms(
  send: Send,
  core: Mapping[str, ArmKind] = CORE_MODULES,
  extra: Sequence[str] = EXTRA_MODULES,
) -> List[DiscoveredArm]:
  """All arms of the instrument (RFV on every candidate address), in EVOware's start-up order.

  ``send(module, command=..., params=...)`` is the backend's ``send_command``. Read-only. An extra
  address whose arm has the kind, X range and X position of one already found is that arm's second
  address and is left out.
  """
  found: List[DiscoveredArm] = []
  extra = [m for m in extra if m not in core and m not in ALIAS_MODULES]
  for module in list(core) + extra:
    try:
      resp = await send(module, command="RFV", params=[0])
    except TecanError as e:
      if e.error_code == 5:  # device not implemented
        continue
      if module not in core:  # an address that never held an arm here: absent
        continue
      raise
    firmware = _first_string(resp)
    kind = classify(firmware)
    if kind is None:
      if module not in core:
        continue
      kind = core[module]
    if module not in core and await _is_alias(send, module, kind, found):
      continue
    found.append(DiscoveredArm(module, kind, firmware))
  order = {m: i for i, m in enumerate(["C5", "C7", "W1", "W3", "C1", "C3"])}
  found.sort(key=lambda a: (_KIND_ORDER[a.kind], order.get(a.module, 99)))
  return found


async def _x_signature(send: Send, module: str, kind: ArmKind) -> Optional[Tuple]:
  """(X range, X position) of an arm, or None when it does not report them."""
  try:
    command = "RPA" if kind == ArmKind.MCA else "RPX"
    rng = _ints(await send(module, command=command, params=[5]))[:1]
    pos = _ints(await send(module, command=command, params=[0]))[:1]
  except TecanError:
    return None
  return (tuple(rng), tuple(pos)) if rng else None


async def _is_alias(send: Send, module: str, kind: ArmKind, found: Sequence[DiscoveredArm]) -> bool:
  mine = await _x_signature(send, module, kind)
  if mine is None:
    return False
  for arm in found:
    if arm.kind == kind and await _x_signature(send, arm.module, kind) == mine:
      return True
  return False


# ---- Envelopes ------------------------------------------------------------------------------


@dataclass(frozen=True)
class ArmEnvelope:
  """Machine ranges (firmware units, 1/10 mm; R and G in the arm's own units) of one arm."""

  module: str
  kind: ArmKind
  x: int
  y: Optional[int] = None
  z: Optional[int] = None
  r: Optional[int] = None  # RoMa rotator
  g: Optional[int] = None  # gripper (RoMa, PnP, MCA)
  channels: Optional[int] = None  # LiHa
  firmware: str = ""


def _ints(resp: Optional[Dict[str, Any]]) -> List[int]:
  out = []
  for value in (resp or {}).get("data") or []:
    try:
      out.append(int(value))
    except (TypeError, ValueError):
      pass
  return out


async def read_envelope(send: Send, arm: DiscoveredArm) -> ArmEnvelope:
  """Read the machine range of every axis of ``arm`` (param 5 of RPX/RPY/RPZ/RPR/RPG, or the
  MCA's RPA5). Read-only. A per-channel axis (LiHa Y and Z) gives its largest value."""

  async def report(command: str, params: Sequence[int] = (5,)) -> List[int]:
    try:
      return _ints(await send(arm.module, command=command, params=list(params)))
    except TecanError:
      return []

  if arm.kind == ArmKind.MCA:
    xyzg = await report("RPA")
    if len(xyzg) < 3:
      raise ValueError(f"{arm.module}: unexpected MCA RPA5 reply {xyzg}")
    return ArmEnvelope(arm.module, arm.kind, xyzg[0], xyzg[1], xyzg[2],
                       g=xyzg[3] if len(xyzg) > 3 else None, firmware=arm.firmware)

  x = await report("RPX")
  if not x:
    raise ValueError(f"{arm.module}: no X range (RPX5)")
  y, z = await report("RPY"), await report("RPZ")
  r = await report("RPR") if arm.kind == ArmKind.ROMA else []
  g = await report("RPG") if arm.kind in (ArmKind.ROMA, ArmKind.PNP) else []
  channels = None
  if arm.kind == ArmKind.LIHA:
    tips = await report("RNT", (1,))
    channels = tips[0] if tips else None
  return ArmEnvelope(
    arm.module, arm.kind, x[0],
    max(y) if y else None, max(z) if z else None,
    r[0] if r else None, g[0] if g else None, channels, arm.firmware,
  )


async def read_envelopes(send: Send, arms: Sequence[DiscoveredArm]) -> List[ArmEnvelope]:
  return [await read_envelope(send, a) for a in arms]


# ---- Rail layout for the X planner ----------------------------------------------------------

# Added to a firmware contact separation when no measured one is given (1/10 mm).
SAFETY_MARGIN = 600


def arm_names(envelopes: Sequence[ArmEnvelope]) -> Dict[str, str]:
  """Planner name per module: liha, liha2, mca, roma, roma2, pnp, ... (numbered from the left)."""
  names: Dict[str, str] = {}
  seen: Dict[ArmKind, int] = {}
  for env in sorted(envelopes, key=lambda e: e.x):
    seen[env.kind] = seen.get(env.kind, 0) + 1
    base = env.kind.value.lower()
    names[env.module] = base if seen[env.kind] == 1 else f"{base}{seen[env.kind]}"
  return names


@dataclass(frozen=True)
class RailLayout:
  specs: Tuple[ArmSpec, ...]  # left to right
  contact: Tuple[int, ...]  # firmware separations between neighbours (X range differences)
  separations: Tuple[int, ...]  # what the planner enforces
  measured: Tuple[bool, ...]  # per pair: True when ``separations`` came from a measurement

  def describe(self) -> str:
    lines = []
    for i, spec in enumerate(self.specs):
      lines.append(f"  {spec.name:6s} {spec.module}  X {spec.minimum}..{spec.maximum}")
      if i < len(self.contact):
        src = "measured" if self.measured[i] else "firmware + margin"
        lines.append(f"      separation {self.separations[i]} ({src}; firmware contact "
                     f"{self.contact[i]})")
    return "\n".join(lines)


def rail_layout(
  envelopes: Sequence[ArmEnvelope],
  measured: Optional[Mapping[Tuple[str, str], int]] = None,
  safety_margin: int = SAFETY_MARGIN,
  leftmost_minimum: int = 0,
) -> RailLayout:
  """Left-to-right order, X limits and separations of the arms, from their firmware X ranges.

  ``measured`` maps a (left module, right module) pair to an operator-measured separation, which
  replaces firmware contact + ``safety_margin`` for that pair. Each arm's minimum X is the left
  neighbour's minimum plus their separation (the leftmost arm's is ``leftmost_minimum``); the
  maximum is the firmware X range. Raises ValueError when two arms report the same X range (no
  order) or a measured separation is below the firmware contact value.
  """
  measured = dict(measured or {})
  ordered = sorted(envelopes, key=lambda e: e.x)
  for a, b in zip(ordered, ordered[1:]):
    if a.x == b.x:
      raise ValueError(f"{a.module} and {b.module} report the same X range {a.x}: order unknown")
  names = arm_names(ordered)
  contact, seps, is_measured = [], [], []
  for a, b in zip(ordered, ordered[1:]):
    c = b.x - a.x
    m = measured.pop((a.module, b.module), None)
    if m is not None and m < c:
      raise ValueError(f"measured separation {a.module}-{b.module} {m} is below the firmware "
                       f"contact value {c}")
    contact.append(c)
    seps.append(m if m is not None else c + safety_margin)
    is_measured.append(m is not None)
  if measured:
    raise ValueError(f"measured separations for pairs that are not neighbours: {sorted(measured)}")
  specs, minimum = [], leftmost_minimum
  for i, env in enumerate(ordered):
    if i:
      minimum += seps[i - 1]
    specs.append(ArmSpec(names[env.module], env.module, env.kind.value, minimum, env.x))
  return RailLayout(tuple(specs), tuple(contact), tuple(seps), tuple(is_measured))


def planner_from_envelopes(envelopes: Sequence[ArmEnvelope], **kwargs):
  """An X planner (``x_layout.evo_planner``) for these arms; ``kwargs`` go to ``rail_layout``."""
  from .x_layout import evo_planner

  layout = rail_layout(envelopes, **kwargs)
  return evo_planner(specs=layout.specs, separations=layout.separations)

"""EVO arm X layout built from operator-measured pairwise separations.

The operator measured (2026-11-11) the closest acceptable X distance between
neighbouring arms, clearance already included, and each arm's permitted X range.
These are *pairwise* separations, not individual arm widths. The planner in
``x_clearance`` works with per-arm extents, so each separation ``s`` is split
into integer extents ``right(left arm) + left(right arm) = s - margin``; the
planner then enforces exactly ``gap >= s`` between neighbours. Non-adjacent
arms cannot meet without first meeting the arm between them (fixed rail order),
so adjacent separations are sufficient.

All values are firmware X coordinates in 1/10 mm (same frame for all arms,
confirmed by the operator on 2026-11-19).
"""

from dataclasses import dataclass
import time
from typing import Callable, Dict, Optional, Sequence, Tuple

from pylabrobot.resources.tecan.tecan_decks import EVO100_SIZE_X, EVO150_SIZE_X, EVO200_SIZE_X

from .x_clearance import Arm, Planner

# Integer margin so every planned target is an integer firmware coordinate.
MARGIN = 1


@dataclass(frozen=True)
class ArmSpec:
  name: str
  module: str
  kind: str
  minimum: int
  maximum: int


# Left-to-right rail order with the operator-reported permitted X ranges.
EVO_ARMS: Tuple[ArmSpec, ...] = (
  ArmSpec("liha", "C5", "LiHa", -140, 13540),
  ArmSpec("mca", "W1", "MCA", 1180, 14860),
  ArmSpec("roma", "C1", "RoMa", 3620, 17280),
)

# Z travel heights for X moves. RoMa travels at its existing PLR park height
# (``EVOBackend._park_roma`` uses Z=2464; its Z range is 2540). LiHa and MCA
# travel fully raised (their Z range), so they are not listed.
EVO_Z_TRAVEL = {"roma": 2464}

# Minimum reference-X distance between neighbours (clearance included).
# MCA-RoMa was 2440 at the minimum end and 2420 at the maximum end; the
# larger (more conservative) value is used everywhere.
# LiHa-MCA: the recorded 1320 was too small. On 2026-11-23 the LiHa (Y -348, moving right to
# X 11347) bumped the MCA (X 12667, Y 1000) and stopped with X drive error 10 at X 10797: contact at
# a separation of about 1870. 2200 = that contact plus ~33 mm clearance (operator-observed bump).
EVO_SEPARATIONS: Tuple[int, ...] = (2200, 2440)


def arms_from_separations(
  specs: Sequence[ArmSpec], separations: Sequence[int], margin: int = MARGIN
) -> Tuple[Arm, ...]:
  """Convert pairwise separations into planner extents (all integers)."""
  if len(separations) != len(specs) - 1:
    raise ValueError("need exactly one separation per neighbouring pair")
  if type(margin) is not int or margin <= 0:
    raise ValueError("margin must be a positive integer")
  left = [0] * len(specs)
  right = [0] * len(specs)
  for i, s in enumerate(separations):
    if type(s) is not int or s <= margin:
      raise ValueError("separations must be integers larger than the margin")
    budget = s - margin
    right[i] = budget // 2
    left[i + 1] = budget - budget // 2
  return tuple(
    Arm(spec.name, spec.module, spec.kind, left[i], right[i], spec.minimum, spec.maximum)
    for i, spec in enumerate(specs)
  )


def evo_planner(
  max_age: float = 5.0,
  clock: Optional[Callable[[], float]] = None,
  specs: Sequence[ArmSpec] = EVO_ARMS,
  separations: Sequence[int] = EVO_SEPARATIONS,
) -> Planner:
  """Planner for the installed LiHa / MCA / RoMa layout."""
  return Planner(
    arms_from_separations(specs, separations),
    margin=MARGIN,
    max_age=max_age,
    clock=clock or time.monotonic,
  )


# ---- Park positions -----------------------------------------------------------------------------
#
# Firmware X ranges (RPX5 / RPA5) depend on the EVO size and on the arms installed: each is the
# arm's travel with its neighbours pushed away, so RoMa 17288 and MCA 15371 here, but MCA 14547 on
# LHA-013 (same EVO 200 size). Parking every arm at range - margin (PLR #1713) leaves only
# 17288 - 15371 = 1917 between MCA and RoMa on this EVO, inside the measured 2440, so the MCA park
# is also kept the measured separation from the RoMa park.

# Park this far (1/10 mm) short of the arm's firmware X range (PLR #1713's default).
PARK_X_MARGIN = 1500
# LiHa park X (``EVOBackend._park_liha`` and the plunger initialization position).
LIHA_PARK_X = 45


def park_x_targets(
  roma_range: Optional[int],
  mca_range: Optional[int],
  margin: int = PARK_X_MARGIN,
  specs: Sequence[ArmSpec] = EVO_ARMS,
  separations: Sequence[int] = EVO_SEPARATIONS,
  liha_x: int = LIHA_PARK_X,
) -> Dict[str, int]:
  """Park X for the RoMa and MCA from their firmware X ranges (None = arm not installed).

  From right to left: each arm parks at ``range - margin``, at most its permitted maximum and at
  least the measured separation left of the arm parked to its right. Raises ValueError, before
  anything moves, when a park would be outside the arm's permitted range or closer than the
  measured separations (to the LiHa park as well).
  """
  ranges = {"roma": roma_range, "mca": mca_range}
  names = [spec.name for spec in specs]
  if names != ["liha", "mca", "roma"]:
    raise ValueError(f"park_x_targets expects arms liha, mca, roma; got {names}")
  if len(separations) != 2:
    raise ValueError("need the LiHa-MCA and MCA-RoMa separations")
  for name, value in ranges.items():
    if value is not None and type(value) is not int:
      raise ValueError(f"{name} X range must be an integer, got {value!r}")

  targets: Dict[str, int] = {}
  right: Optional[Tuple[int, int]] = None  # (index, park X) of the nearest parked arm to the right
  for index in (2, 1):
    spec = specs[index]
    arm_range = ranges[spec.name]
    if arm_range is None:
      continue
    x = min(arm_range - margin, spec.maximum)
    if right is not None:
      x = min(x, right[1] - sum(separations[index : right[0]]))
    if x < spec.minimum:
      raise ValueError(
        f"{spec.name} park X {x} is below its permitted minimum {spec.minimum} "
        f"(X range {arm_range}, parks {targets})"
      )
    targets[spec.name] = x
    right = (index, x)
  if right is not None and right[1] - liha_x < sum(separations[: right[0]]):
    raise ValueError(
      f"{specs[right[0]].name} park X {right[1]} is closer than {sum(separations[: right[0]])} "
      f"to the LiHa park X {liha_x}"
    )
  return targets


# RoMa firmware X range = deck width - this (1/10 mm). Deck width minus RPX5 on the logged
# instruments: 1862 (ours, 17288), 1854-1873 (LHA-013 / LHA-015, 17277-17296) on an EVO 200 and
# 1877 on the EVO 100 of PLR #1713 (7523).
ROMA_X_RANGE_SHORT_OF_DECK = 1865
EVO_DECK_SIZES_X = (EVO100_SIZE_X, EVO150_SIZE_X, EVO200_SIZE_X)


def evo_size_from_roma_range(roma_range: int, tolerance: int = 200) -> Optional[float]:
  """The deck width in mm (``tecan_decks.EVO*_SIZE_X``) of the EVO whose RoMa reports this
  firmware X range, or None when no EVO size is within ``tolerance`` (1/10 mm)."""
  for size_x in EVO_DECK_SIZES_X:
    if abs(size_x * 10 - ROMA_X_RANGE_SHORT_OF_DECK - roma_range) <= tolerance:
      return size_x
  return None

"""No arm code may send a command that writes flash memory or the calibration of an axis."""

import re
import unittest
from pathlib import Path

FORBIDDEN = (
  "AAT AAZ ACW ARE ARX ARY ARZ ATP AWE CST NOC NOK PIF RAT RAZ SAS SAX SAY SBC SBK SCC SED "
  "SEO SFV SGD SGO SHS SKA SLX SLY SLZ SMC SOF SOX SOY SOZ SRS SRX SRY SRZ SST SXT SYB SYS"
).split()


class ForbiddenCommandTests(unittest.TestCase):
  """Scans the sources of the EVO backend."""

  def test_no_source_sends_a_forbidden_command(self):
    pattern = re.compile(r"""["'](%s)["'0-9,]""" % "|".join(FORBIDDEN))
    found = []
    for path in sorted(Path(__file__).parent.glob("*.py")):
      if path.name.endswith("_tests.py"):
        continue
      for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if pattern.search(line):
          found.append(f"{path.name}:{number}: {line.strip()}")
    self.assertEqual(found, [])


if __name__ == "__main__":
  unittest.main()

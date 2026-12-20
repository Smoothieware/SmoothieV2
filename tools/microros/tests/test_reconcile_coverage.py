"""T16: the case inventory, manifest, resource families and tests reconcile with zero gaps."""
import json
from pathlib import Path
import subprocess
import sys
import unittest

TOOL = Path(__file__).resolve().parents[1] / "reconcile_coverage.py"


class ReconcileCoverageTests(unittest.TestCase):
    def test_zero_gaps(self):
        run = subprocess.run([sys.executable, str(TOOL)], text=True, capture_output=True, check=False)
        self.assertTrue(run.stdout.strip(), run.stderr[-2000:])
        lines = [json.loads(line) for line in run.stdout.splitlines()]
        errors = [line for line in lines if line["type"] == "error"]
        self.assertEqual(errors, [])
        self.assertEqual(run.returncode, 0, run.stderr[-2000:])
        summary = lines[-1]
        self.assertEqual((summary["services"], summary["publishers"]), (26, 13))
        self.assertGreater(summary["pass"], 0)


if __name__ == "__main__":
    unittest.main()

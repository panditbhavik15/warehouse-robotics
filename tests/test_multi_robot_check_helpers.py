#!/usr/bin/env python3
"""Timeout/retry helpers of tools/run_multi_robot_check.py (issue #137)."""
from __future__ import annotations

import importlib.util
import subprocess
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
_spec = importlib.util.spec_from_file_location(
    "run_multi_robot_check", ROOT / "tools" / "run_multi_robot_check.py"
)
check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check)


class ShTests(unittest.TestCase):
    def test_timeout_is_returned_not_raised(self):
        result = check.sh("sleep 5; echo late", timeout=0.3)
        self.assertEqual(result.returncode, 124)
        self.assertIn("timed out", result.stderr)

    def test_normal_command_is_unchanged(self):
        result = check.sh("echo ok")
        self.assertEqual((result.returncode, result.stdout.strip()), (0, "ok"))

    def test_timeout_keeps_partial_output(self):
        exc = subprocess.TimeoutExpired("cmd", 1.0, output=b"partial", stderr=None)
        with mock.patch.object(check.subprocess, "run", side_effect=exc):
            result = check.sh("cmd", timeout=1.0)
        self.assertEqual(result.returncode, 124)
        self.assertEqual(result.stdout, "partial")


class RetryTests(unittest.TestCase):
    def fake(self, outputs):
        results = iter(
            subprocess.CompletedProcess("x", 0, out, "") for out in outputs
        )
        return mock.patch.object(check, "bash", side_effect=lambda *a, **k: next(results))

    def test_one_slow_start_is_absorbed(self):
        with self.fake(["", "data"]), mock.patch.object(check.time, "sleep"):
            result = check.bash_retry("probe", Path("setup"), attempts=3)
        self.assertEqual(result.stdout, "data")

    def test_missing_data_still_fails_after_bounded_attempts(self):
        with self.fake(["", "", ""]) as patched, mock.patch.object(check.time, "sleep"):
            result = check.bash_retry("probe", Path("setup"), attempts=3)
        self.assertEqual(result.stdout, "")
        self.assertEqual(patched.call_count if hasattr(patched, "call_count") else 3, 3)

    def test_success_on_first_try_does_not_retry(self):
        with self.fake(["data"]) as patched, mock.patch.object(check.time, "sleep") as sleep:
            check.bash_retry("probe", Path("setup"), attempts=3)
        sleep.assert_not_called()


if __name__ == "__main__":
    unittest.main()

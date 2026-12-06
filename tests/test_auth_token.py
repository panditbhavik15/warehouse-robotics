#!/usr/bin/env python3
"""Shared-secret resolution for the fleet bridge (issue #110)."""
from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

from valtoryn_facility.auth_token import ENV_VAR, TokenError, resolve_token  # noqa: E402


class ResolveTokenTests(unittest.TestCase):
    def test_nothing_configured_means_no_token(self):
        self.assertEqual(resolve_token(None, None, {}), (None, []))

    def test_environment_variable_is_used_silently(self):
        self.assertEqual(resolve_token(None, None, {ENV_VAR: "s3"}), ("s3", []))

    def test_cli_token_still_works_but_warns_about_the_process_list(self):
        token, warnings = resolve_token("cli-secret", None, {})
        self.assertEqual(token, "cli-secret")
        self.assertEqual(len(warnings), 1)
        self.assertIn("process list", warnings[0])
        self.assertNotIn("cli-secret", warnings[0])  # never echo the secret

    def test_token_file_wins_over_environment_and_is_stripped(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "token"
            path.write_text("  from-file \nignored second line\n")
            self.assertEqual(
                resolve_token(None, path, {ENV_VAR: "from-env"}), ("from-file", [])
            )

    def test_cli_token_and_file_together_are_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "token"
            path.write_text("x\n")
            with self.assertRaises(TokenError):
                resolve_token("cli", path, {})

    def test_missing_or_empty_token_file_is_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(TokenError):
                resolve_token(None, Path(tmp) / "absent", {})
            empty = Path(tmp) / "empty"
            empty.write_text("\n")
            with self.assertRaises(TokenError):
                resolve_token(None, empty, {})
            blank = Path(tmp) / "blank"
            blank.write_text("")
            with self.assertRaises(TokenError):
                resolve_token(None, blank, {})


if __name__ == "__main__":
    unittest.main()

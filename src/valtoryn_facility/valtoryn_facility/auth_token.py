#!/usr/bin/env python3
"""Resolve a shared secret without putting it on the command line.

A secret passed as ``--token VALUE`` is visible to every local user in the
process list (``ps``, ``/proc/<pid>/cmdline``). Prefer, in this order of
precedence (later wins): the ``VALTORYN_API_TOKEN`` environment variable, then
a token file (first line, whitespace stripped). The legacy command-line value
is still accepted with a warning so existing launch scripts keep working.
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Mapping

ENV_VAR = "VALTORYN_API_TOKEN"


class TokenError(ValueError):
    """The token configuration is inconsistent or unreadable."""


def resolve_token(
    cli_token: str | None = None,
    token_file: str | Path | None = None,
    environ: Mapping[str, str] | None = None,
) -> tuple[str | None, list[str]]:
    """Return ``(token or None, warnings)``.

    Raises :class:`TokenError` if both a CLI token and a token file are given,
    or if the token file cannot be read or is empty."""
    environ = os.environ if environ is None else environ
    warnings: list[str] = []
    if cli_token and token_file:
        raise TokenError("use either a command-line token or a token file, not both")
    token = cli_token or None
    if cli_token:
        warnings.append(
            "a command-line token exposes the secret in the process list; "
            f"prefer {ENV_VAR} or a token file"
        )
    if token is None:
        token = environ.get(ENV_VAR) or None
    if token_file is not None:
        try:
            lines = Path(token_file).read_text(encoding="utf-8").splitlines()
        except OSError as exc:
            raise TokenError(f"cannot read token file: {exc.strerror or exc}") from exc
        token = lines[0].strip() if lines else ""
        if not token:
            raise TokenError("token file is empty")
    return token, warnings

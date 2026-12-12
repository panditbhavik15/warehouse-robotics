"""Offline tooling for the Valtoryn warehouse workspace.

Installed as ``valtoryn_tooling`` (see the root ``pyproject.toml``) so tests and
other modules import these helpers by package name, without ``sys.path``
changes. The modules still run as scripts: ``python tools/check_docs.py``.
"""

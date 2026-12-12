# Contributing

Thank you for considering a contribution to Valtoryn Warehouse Robotics. Contributions are welcome through issues and pull requests. The repository is an active engineering prototype; the [implementation status](docs/engineering/IMPLEMENTATION_STATUS.md) is the current reference for what exists and what remains unvalidated.

## Development baseline

The maintained CI baseline is ROS 2 Jazzy on Ubuntu 24.04 with Gazebo Harmonic. The static/offline checks use Python 3.12 in CI. ROS/Gazebo integration work should be tested in the same supported environment where possible.

Before making a change:

1. Read the relevant architecture specification and the implementation-status document.
2. Check open issues and recent commits so work does not duplicate or contradict an active change.
3. Keep changes focused. Record a significant dependency or architecture change in an ADR before introducing it.
4. Do not represent simulation, mock, or generated evidence as physical validation.

## Local validation

For documentation, configuration, facility, and Python changes, install the workspace packages once, then run the applicable checks:

```bash
pip install -r requirements-ci.txt
pip install --no-deps -e ./src/valtoryn_facility -e ./src/valtoryn_drive \
  -e ./src/valtoryn_lifecycle -e ./src/valtoryn_safety -e .
```

The editable install puts `valtoryn_tooling` (the `tools/` directory) and the library packages on the import path. The tools and tests then import by package name, without `sys.path` edits.

```bash
python tools/check_docs.py
python tools/check_config.py
python tools/check_interfaces.py
python tools/check_facility.py
python tools/run_fleet_sim.py
python -m unittest discover -s tests -p "test_*.py" -v
```

For ROS 2 and simulation changes, also build the workspace with `colcon build` in a sourced ROS 2 Jazzy environment and run the relevant integration tool, such as `tools/run_spike.py`, `tools/run_scenarios.py`, or `tools/run_multi_robot_check.py`. State exactly which commands ran and where. Do not say a check passed if it was not executed.

## Pull request expectations

A pull request should:

- Explain the user-visible or engineering problem and the chosen approach.
- Identify affected packages, interfaces, configuration, documentation, and compatibility assumptions.
- Include tests for changed behavior and regression coverage for fixed defects.
- Include a concise validation record with commands, environment, and results.
- Call out unresolved risks, skipped tests, hardware dependencies, and evidence limitations.
- Update the implementation-status and related documents when implementation or validation status changes.

Use descriptive titles and conventional, scoped commits (for example, `fix(drive): reject non-finite wheel commands`). Keep the PR focused; avoid unrelated formatting or generated artifacts.

## Evidence and safety rules

| Label | Meaning |
|---|---|
| `[FACT]` | Supported by a source that was actually opened and read |
| `[CALC]` | Derived calculation with formula and input provenance |
| `[EST]` | Engineering estimate or assumption with its basis |
| `[REC]` | Recommendation or proposal, not an established fact |
| `[UNRESOLVED]` | Not established; state what would resolve it |

Distinguish **implemented**, **build-tested**, **simulated**, and **physically validated**. E0–E4 engineering evidence and L0–L4 safety evidence are separate. A passing simulation test is never physical validation or safety certification.

Do not claim that a component is safe around people, that a safety function is implemented, or that a physical robot was tested unless traceable evidence supports that exact statement. The docking and material-handling stubs are intentionally fail-closed. Do not make them return success merely to obtain a green simulation.

## Repository integrity

- Never fabricate authorship, commits, timestamps, test results, benchmarks, sources, or hardware measurements.
- Do not add bots or AI tools as contributors, commit co-authors, or repository members.
- Do not manipulate Git author or committer metadata.
- Never rewrite published history or force-push shared branches.
- Never commit credentials, tokens, private data, temporary files, or unrelated artifacts.
- Follow the [Code of Conduct](CODE_OF_CONDUCT.md) and the [Security Policy](SECURITY.md).

## Documentation

Technical sources belong under `docs/` in the appropriate research, architecture, engineering, or references directory. Cite only sources actually inspected. Record title, organization, URL, revision/publication date when available, access date, and the claim the source supports. For paywalled standards, state that the full text was not inspected unless it was.

Run `python tools/check_docs.py` before opening a documentation PR. It checks internal links, anchors, source IDs, and document structure.

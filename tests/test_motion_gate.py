#!/usr/bin/env python3
"""Tests for the fail-closed motion gate and its wiring (issue #88).

Covers the pure consumer policy: no verdict, stale verdict, DENY, ALLOW,
ALLOW_DEGRADED, bad inputs and bad parameters. Also checks the static wiring
that the issue asked for: the three-way status message is registered, the
bringup starts both safety nodes, and the simulation keeps the gate opt-in.

Run: python -m unittest tests.test_motion_gate -v
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_safety"))

from valtoryn_safety.motion_gate import (  # noqa: E402
    REASON_ALLOW,
    REASON_ALLOW_DEGRADED,
    REASON_DENY,
    REASON_INVALID,
    REASON_NO_VERDICT,
    REASON_STALE,
    MotionGateCore,
)
from valtoryn_safety.safety_gate import (  # noqa: E402
    Verdict,
    verdict_code,
    verdict_from_code,
)
from valtoryn_safety.sim_safety_status_node import (  # noqa: E402
    SIMULATED_STATE_ID,
    status_values,
)


def core_with(verdict: Verdict | None = None, receipt: float = 100.0) -> MotionGateCore:
    core = MotionGateCore(gate_timeout=0.5, degraded_speed_scale=0.5)
    if verdict is not None:
        core.on_gate(verdict, receipt)
    return core


class MotionGateCoreTests(unittest.TestCase):
    def test_no_verdict_ever_received_publishes_zero(self):
        command = core_with().command(0.4, 0.2, now=100.0)
        self.assertEqual((command.linear_x, command.angular_z), (0.0, 0.0))
        self.assertFalse(command.allowed)
        self.assertEqual(command.reason, REASON_NO_VERDICT)

    def test_allow_passes_the_request_through(self):
        command = core_with(Verdict.ALLOW).command(0.4, -0.2, now=100.0)
        self.assertAlmostEqual(command.linear_x, 0.4)
        self.assertAlmostEqual(command.angular_z, -0.2)
        self.assertTrue(command.allowed)
        self.assertEqual(command.reason, REASON_ALLOW)

    def test_deny_publishes_zero(self):
        command = core_with(Verdict.DENY).command(0.4, 0.2, now=100.0)
        self.assertEqual((command.linear_x, command.angular_z), (0.0, 0.0))
        self.assertFalse(command.allowed)
        self.assertEqual(command.reason, REASON_DENY)

    def test_degraded_verdict_scales_the_request(self):
        command = core_with(Verdict.ALLOW_DEGRADED).command(0.4, 0.2, now=100.0)
        self.assertAlmostEqual(command.linear_x, 0.2)
        self.assertAlmostEqual(command.angular_z, 0.1)
        self.assertTrue(command.allowed)
        self.assertEqual(command.reason, REASON_ALLOW_DEGRADED)

    def test_stale_verdict_publishes_zero(self):
        core = MotionGateCore(gate_timeout=0.5)
        core.on_gate(Verdict.ALLOW, receipt=100.0)
        command = core.command(0.4, 0.0, now=100.6)
        self.assertEqual((command.linear_x, command.angular_z), (0.0, 0.0))
        self.assertFalse(command.allowed)
        self.assertEqual(command.reason, REASON_STALE)

    def test_a_fresh_verdict_restores_motion(self):
        core = core_with(Verdict.DENY, receipt=100.0)
        self.assertFalse(core.command(0.4, 0.0, now=100.1).allowed)
        core.on_gate(Verdict.ALLOW, receipt=100.2)
        self.assertTrue(core.command(0.4, 0.0, now=100.3).allowed)

    def test_non_finite_time_values_fail_closed(self):
        for now in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(now=now):
                command = core_with(Verdict.ALLOW).command(0.4, 0.0, now=now)
                self.assertFalse(command.allowed)
                self.assertEqual(command.linear_x, 0.0)
                self.assertEqual(command.reason, REASON_STALE)

    def test_a_verdict_from_the_future_beyond_timeout_fails_closed(self):
        command = core_with(Verdict.ALLOW, receipt=110.0).command(
            0.4, 0.0, now=100.0
        )
        self.assertFalse(command.allowed)
        self.assertEqual(command.reason, REASON_STALE)

    def test_a_non_finite_request_fails_closed(self):
        for linear, angular in (
            (float("nan"), 0.0),
            (0.0, float("inf")),
            (float("-inf"), 0.0),
        ):
            with self.subTest(linear=linear, angular=angular):
                command = core_with(Verdict.ALLOW).command(
                    linear, angular, now=100.0
                )
                self.assertFalse(command.allowed)
                self.assertEqual(command.linear_x, 0.0)
                self.assertEqual(command.angular_z, 0.0)
                self.assertEqual(command.reason, REASON_INVALID)

    def test_a_deny_verdict_wins_over_a_bad_request(self):
        command = core_with(Verdict.DENY).command(float("nan"), 0.0, now=100.0)
        self.assertEqual(command.reason, REASON_DENY)

    def test_degraded_scale_is_configurable(self):
        core = MotionGateCore(degraded_speed_scale=0.25)
        core.on_gate(Verdict.ALLOW_DEGRADED, receipt=100.0)
        command = core.command(0.4, 0.0, now=100.1)
        self.assertAlmostEqual(command.linear_x, 0.1)

    def test_a_zero_degraded_scale_stops_motion(self):
        core = MotionGateCore(degraded_speed_scale=0.0)
        core.on_gate(Verdict.ALLOW_DEGRADED, receipt=100.0)
        command = core.command(0.4, 0.0, now=100.1)
        self.assertEqual(command.linear_x, 0.0)
        self.assertTrue(command.allowed)

    def test_bad_parameters_are_refused(self):
        for kwargs in (
            {"gate_timeout": 0.0},
            {"gate_timeout": -0.5},
            {"gate_timeout": float("nan")},
            {"degraded_speed_scale": -0.1},
            {"degraded_speed_scale": 1.5},
            {"degraded_speed_scale": float("inf")},
        ):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    MotionGateCore(**kwargs)


class VerdictCodeTests(unittest.TestCase):
    def test_codes_round_trip(self):
        for verdict in (Verdict.ALLOW, Verdict.ALLOW_DEGRADED, Verdict.DENY):
            with self.subTest(verdict=verdict):
                self.assertIs(verdict_from_code(verdict_code(verdict)), verdict)

    def test_codes_match_the_message_constants(self):
        self.assertEqual(verdict_code(Verdict.ALLOW), 0)
        self.assertEqual(verdict_code(Verdict.ALLOW_DEGRADED), 1)
        self.assertEqual(verdict_code(Verdict.DENY), 2)

    def test_an_unknown_code_is_refused(self):
        for code in (-1, 3, 99):
            with self.subTest(code=code):
                with self.assertRaises(ValueError):
                    verdict_from_code(code)


class SimulatedStatusTests(unittest.TestCase):
    """The simulated status source says clearly that it is simulated."""

    def test_healthy_values_allow_motion(self):
        values = status_values()
        self.assertTrue(values["safety_domain_alive"])
        self.assertTrue(values["protective_field_clear"])
        self.assertFalse(values["emergency_stop_active"])
        self.assertFalse(values["degraded_mode"])

    def test_the_state_id_marks_the_data_as_simulated(self):
        self.assertIn("SIMULATED", SIMULATED_STATE_ID)
        self.assertEqual(status_values()["safety_state_id"], SIMULATED_STATE_ID)

    def test_degraded_mode_is_optional(self):
        self.assertTrue(status_values(degraded_mode=True)["degraded_mode"])

    def test_the_node_logs_that_it_is_not_a_safety_domain(self):
        source = (ROOT / "src/valtoryn_safety/valtoryn_safety/sim_safety_status_node.py")
        text = source.read_text(encoding="utf-8")
        self.assertIn("SIMULATED SafetyStatus source", text)
        self.assertIn("safety domain and say nothing about real safety", text)


class WiringTests(unittest.TestCase):
    """The static half of issue #88: launch entry, message, consumer."""

    def read(self, relative: str) -> str:
        return (ROOT / relative).read_text(encoding="utf-8")

    def test_status_message_is_registered(self):
        self.assertTrue(
            (ROOT / "src/valtoryn_interfaces/msg/SafetyGateStatus.msg").is_file()
        )
        self.assertIn(
            "msg/SafetyGateStatus.msg",
            self.read("src/valtoryn_interfaces/CMakeLists.txt"),
        )

    def test_bringup_starts_the_monitor_and_the_gate(self):
        launch = self.read("src/valtoryn_bringup/launch/safety_gate.launch.py")
        self.assertIn("valtoryn-safety-monitor", launch)
        self.assertIn("valtoryn-safety-gate", launch)
        self.assertIn("simulated_safety_status", launch)

    def test_simulation_starts_the_gate_only_when_asked(self):
        sim = self.read("src/valtoryn_bringup/launch/sim_bringup.launch.py")
        self.assertIn('"safety_gate"', sim)
        self.assertIn('default_value="False"', sim)
        self.assertIn("safety_gate.launch.py", sim)

    def test_gate_entry_point_is_installed(self):
        setup = self.read("src/valtoryn_safety/setup.py")
        self.assertIn("valtoryn-safety-gate", setup)

    def test_scripts_install_under_the_safety_package(self):
        # A copy-paste from valtoryn_drive put the scripts in the wrong prefix,
        # so `ros2 run valtoryn_safety ...` found no executable.
        setup_cfg = self.read("src/valtoryn_safety/setup.cfg")
        self.assertIn("install_scripts=$base/lib/valtoryn_safety", setup_cfg)
        self.assertIn("script_dir=$base/lib/valtoryn_safety", setup_cfg)

    def test_consumer_reads_a_verdict_and_refuses_unknown_codes(self):
        node = self.read(
            "src/valtoryn_safety/valtoryn_safety/safety_gate_consumer_node.py"
        )
        self.assertIn("verdict_from_code", node)
        self.assertIn("Verdict.DENY", node)

    def test_monitor_publishes_the_three_way_verdict(self):
        node = self.read("src/valtoryn_safety/valtoryn_safety/safety_monitor_node.py")
        self.assertIn("/safety_gate_status", node)
        self.assertIn("verdict_code", node)

    def test_simulation_uses_the_labelled_simulated_status_source(self):
        launch = self.read("src/valtoryn_bringup/launch/safety_gate.launch.py")
        self.assertIn("valtoryn-sim-safety-status", launch)
        self.assertIn('"simulated_status"', launch)
        sim = self.read("src/valtoryn_bringup/launch/sim_bringup.launch.py")
        self.assertIn('"simulated_status": "True"', sim)

    def test_scenario_runner_can_enable_the_gate(self):
        runner = self.read("tools/run_scenarios.py")
        self.assertIn("--safety-gate", runner)
        self.assertIn("safety_gate:=True", runner)

    def test_runner_checks_that_a_reused_stack_is_alive(self):
        runner = self.read("tools/run_scenarios.py")
        self.assertIn("def simulation_is_ready", runner)
        self.assertIn("action_listed and simulation_is_ready", runner)
        self.assertIn("ros2 lifecycle get /bt_navigator", runner)

    def test_ci_runs_the_scenarios_with_the_gate(self):
        workflow = self.read(".github/workflows/checks.yml")
        self.assertIn("--safety-gate", workflow)


if __name__ == "__main__":
    unittest.main()

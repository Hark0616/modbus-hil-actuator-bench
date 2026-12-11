"""End-to-end HIL bench tests against the live Modbus TCP ActuatorSimulator."""

from __future__ import annotations

import sqlite3
from pathlib import Path
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET

from pymodbus.client import ModbusTcpClient

from hil_bench.actuator_sim import (
    ActuatorSimulator,
    CMD_IDLE,
    CMD_MOVE,
    FAULT_DELAY_MS,
    FAULT_NONE,
    FAULT_OVERCURRENT,
    FAULT_STUCK_VALVE,
    FLAG_DELAY_MS,
    FLAG_OVERCURRENT,
    FLAG_STUCK_VALVE,
    FSM_FAULT,
    FSM_HOLDING,
    FSM_IDLE,
    HR_COMMAND_WORD,
    HR_DEADBAND,
    HR_FAULT_INJECT,
    HR_FAULT_RESET,
    HR_RAMP_RATE,
    HR_SETPOINT_PCT_X100,
    IR_ACTUAL_POS_X100,
    IR_BOARD_TEMP_DC,
    IR_FAULT_FLAGS,
    IR_FSM_STATE,
    IR_MOTOR_CURRENT_MA,
)
from hil_bench.contract import ContractValidator
from hil_bench.runner import main as runner_main, run_bench
from hil_bench.storage import HilStorage


class TestHilBenchEndToEnd(unittest.TestCase):
    """End-to-end verification of simulator, contract, endurance, faults, and reports."""

    def _connect(self, port: int, timeout: float = 1.5, retries: int = 1) -> ModbusTcpClient:
        client = ModbusTcpClient("127.0.0.1", port=port, timeout=timeout, retries=retries)
        self.assertTrue(client.connect(), "Failed to connect to ActuatorSimulator")
        return client

    def test_contract_passes_on_healthy_simulator(self) -> None:
        with ActuatorSimulator() as sim:
            client = self._connect(sim.port)
            try:
                report = ContractValidator(client, unit_id=1).validate()
                self.assertTrue(report.passed, [c for c in report.checks if not c.passed])
                self.assertEqual(report.failed_count, 0)
                self.assertGreaterEqual(report.passed_count, 13)
            finally:
                client.close()

    def test_contract_detects_out_of_range_input_register(self) -> None:
        with ActuatorSimulator() as sim:
            # Force board temperature outside [150, 950] directly in datastore
            sim.set_input_register(IR_BOARD_TEMP_DC, 1200)
            client = self._connect(sim.port)
            try:
                report = ContractValidator(client, unit_id=1).validate()
                self.assertFalse(report.passed)
                failed_names = {c.name for c in report.checks if not c.passed}
                self.assertIn("ir.board_temp_dc.bounds", failed_names)
            finally:
                client.close()

    def test_contract_detects_out_of_range_holding_register(self) -> None:
        with ActuatorSimulator() as sim:
            sim.set_holding_register(HR_RAMP_RATE, 9999)
            client = self._connect(sim.port)
            try:
                report = ContractValidator(client, unit_id=1).validate()
                self.assertFalse(report.passed)
                failed_names = {c.name for c in report.checks if not c.passed}
                self.assertIn("hr.ramp_rate.bounds", failed_names)
            finally:
                client.close()

    def test_contract_detects_firmware_version_mismatch(self) -> None:
        with ActuatorSimulator(fw_version=199) as sim:
            client = self._connect(sim.port)
            try:
                report = ContractValidator(client, unit_id=1).validate()
                self.assertFalse(report.passed)
                failed_names = {c.name for c in report.checks if not c.passed}
                self.assertIn("ir.fw_version.expected", failed_names)
            finally:
                client.close()

    def test_endurance_step_cycles_reach_setpoint_within_deadband(self) -> None:
        with ActuatorSimulator() as sim:
            client = self._connect(sim.port)
            try:
                deadband = 50
                client.write_register(HR_RAMP_RATE, 800, device_id=1)
                client.write_register(HR_DEADBAND, deadband, device_id=1)
                client.write_register(HR_COMMAND_WORD, CMD_MOVE, device_id=1)

                for target in (10000, 5000, 0):
                    client.write_register(HR_SETPOINT_PCT_X100, target, device_id=1)
                    deadline = time.monotonic() + 2.5
                    settled = False
                    while time.monotonic() < deadline:
                        resp = client.read_input_registers(0, count=6, device_id=1)
                        self.assertFalse(resp.isError())
                        pos = resp.registers[IR_ACTUAL_POS_X100]
                        fsm = resp.registers[IR_FSM_STATE]
                        if abs(pos - target) <= deadband and fsm == FSM_HOLDING:
                            settled = True
                            break
                        time.sleep(0.02)
                    self.assertTrue(settled, f"Valve did not settle at target={target}")
            finally:
                client.close()

    def test_stuck_valve_fault_and_reset_recovery(self) -> None:
        with ActuatorSimulator(stuck_timeout_s=0.15) as sim:
            client = self._connect(sim.port)
            try:
                client.write_register(HR_FAULT_INJECT, FAULT_STUCK_VALVE, device_id=1)
                client.write_register(HR_SETPOINT_PCT_X100, 8500, device_id=1)
                client.write_register(HR_COMMAND_WORD, CMD_MOVE, device_id=1)

                deadline = time.monotonic() + 1.0
                faulted = False
                while time.monotonic() < deadline:
                    resp = client.read_input_registers(0, count=6, device_id=1)
                    self.assertFalse(resp.isError())
                    pos = resp.registers[IR_ACTUAL_POS_X100]
                    fsm = resp.registers[IR_FSM_STATE]
                    flags = resp.registers[IR_FAULT_FLAGS]
                    if fsm == FSM_FAULT and (flags & FLAG_STUCK_VALVE):
                        self.assertLessEqual(pos, 50, "Position moved despite stuck fault")
                        faulted = True
                        break
                    time.sleep(0.02)
                self.assertTrue(faulted, "STUCK_VALVE fault did not latch")

                # Clear fault via fault_reset=1 and verify motion resumes
                client.write_register(HR_FAULT_RESET, 1, device_id=1)
                deadline = time.monotonic() + 1.0
                recovered = False
                while time.monotonic() < deadline:
                    resp = client.read_input_registers(0, count=6, device_id=1)
                    if (
                        resp.registers[IR_FSM_STATE] != FSM_FAULT
                        and resp.registers[IR_FAULT_FLAGS] == 0
                    ):
                        recovered = True
                        break
                    time.sleep(0.02)
                self.assertTrue(recovered, "Fault did not clear after fault_reset=1")

                client.write_register(HR_FAULT_RESET, 0, device_id=1)
                client.write_register(HR_COMMAND_WORD, CMD_IDLE, device_id=1)
            finally:
                client.close()

    def test_overcurrent_fault_and_reset_recovery(self) -> None:
        with ActuatorSimulator() as sim:
            client = self._connect(sim.port)
            try:
                client.write_register(HR_FAULT_INJECT, FAULT_OVERCURRENT, device_id=1)
                deadline = time.monotonic() + 0.8
                latched = False
                while time.monotonic() < deadline:
                    resp = client.read_input_registers(0, count=6, device_id=1)
                    self.assertFalse(resp.isError())
                    current = resp.registers[IR_MOTOR_CURRENT_MA]
                    fsm = resp.registers[IR_FSM_STATE]
                    flags = resp.registers[IR_FAULT_FLAGS]
                    if fsm == FSM_FAULT and (flags & FLAG_OVERCURRENT) and current >= 3000:
                        latched = True
                        break
                    time.sleep(0.02)
                self.assertTrue(latched, "OVERCURRENT fault did not latch")

                client.write_register(HR_FAULT_RESET, 1, device_id=1)
                deadline = time.monotonic() + 0.8
                cleared = False
                while time.monotonic() < deadline:
                    resp = client.read_input_registers(0, count=6, device_id=1)
                    if (
                        resp.registers[IR_FSM_STATE] == FSM_IDLE
                        and resp.registers[IR_FAULT_FLAGS] == 0
                    ):
                        cleared = True
                        break
                    time.sleep(0.02)
                self.assertTrue(cleared, "OVERCURRENT fault did not reset cleanly")
            finally:
                client.close()

    def test_timeout_and_retry_sweep_with_delay_fault(self) -> None:
        with ActuatorSimulator(fault_delay_ms=250) as sim:
            ctrl = self._connect(sim.port, timeout=1.5)
            fast = self._connect(sim.port, timeout=0.05, retries=0)
            tolerant = self._connect(sim.port, timeout=0.8, retries=2)
            try:
                ctrl.write_register(HR_FAULT_INJECT, FAULT_DELAY_MS, device_id=1)

                timed_out = False
                try:
                    resp_fast = fast.read_input_registers(0, count=6, device_id=1)
                    timed_out = resp_fast.isError()
                except Exception:
                    timed_out = True
                self.assertTrue(timed_out, "Short-timeout client should fail under 250ms delay")

                resp_ok = tolerant.read_input_registers(0, count=6, device_id=1)
                self.assertFalse(resp_ok.isError())
                self.assertTrue(resp_ok.registers[IR_FAULT_FLAGS] & FLAG_DELAY_MS)

                ctrl.write_register(HR_FAULT_INJECT, FAULT_NONE, device_id=1)
                time.sleep(0.05)
                resp_clean = ctrl.read_input_registers(0, count=6, device_id=1)
                self.assertFalse(resp_clean.isError())
                self.assertEqual(resp_clean.registers[IR_FAULT_FLAGS] & FLAG_DELAY_MS, 0)
            finally:
                fast.close()
                tolerant.close()
                ctrl.close()

    def test_sqlite_persistence_and_latency_stats(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            db_path = tmp / "hil.db"
            md_path = tmp / "hil.md"
            xml_path = tmp / "junit.xml"

            exit_code, summary = run_bench(
                cycles=2,
                db_path=db_path,
                report_path=md_path,
                junit_path=xml_path,
            )
            self.assertEqual(exit_code, 0)
            self.assertEqual(summary["status"], "PASSED")
            self.assertEqual(summary["pass_rate"], 100.0)
            self.assertEqual(summary["cycle_steps_recorded"], 6)
            self.assertEqual(summary["fault_scenarios_recorded"], 2)
            self.assertGreater(summary["avg_latency_ms"], 0.0)
            self.assertGreaterEqual(summary["p95_latency_ms"], summary["avg_latency_ms"])

            with HilStorage(db_path) as storage:
                reloaded = storage.get_run_summary(summary["id"])
                self.assertEqual(reloaded["total_checks"], summary["total_checks"])

            conn = sqlite3.connect(str(db_path))
            try:
                tables = {
                    row[0]
                    for row in conn.execute(
                        "SELECT name FROM sqlite_master WHERE type='table'"
                    ).fetchall()
                }
                self.assertTrue({"runs", "cycles", "checks", "faults"}.issubset(tables))
            finally:
                conn.close()

    def test_cli_generates_markdown_and_junit_reports(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            db_path = tmp / "cli.db"
            md_path = tmp / "cli.md"
            xml_path = tmp / "cli.xml"

            rc = runner_main(
                [
                    "--sim",
                    "--cycles",
                    "1",
                    "--db",
                    str(db_path),
                    "--report",
                    str(md_path),
                    "--junit",
                    str(xml_path),
                ]
            )
            self.assertEqual(rc, 0)
            self.assertTrue(db_path.is_file() and db_path.stat().st_size > 0)
            self.assertTrue(md_path.is_file() and md_path.stat().st_size > 0)
            self.assertTrue(xml_path.is_file() and xml_path.stat().st_size > 0)

            md_text = md_path.read_text(encoding="utf-8")
            self.assertIn("# Modbus HIL Actuator Bench Report", md_text)
            self.assertIn("## Summary Metrics", md_text)
            self.assertIn("OVERCURRENT", md_text)
            self.assertIn("STUCK_VALVE", md_text)

            tree = ET.parse(xml_path)
            suite = tree.getroot().find("testsuite")
            self.assertIsNotNone(suite)
            assert suite is not None
            self.assertEqual(suite.attrib["failures"], "0")
            self.assertGreaterEqual(int(suite.attrib["tests"]), 10)


if __name__ == "__main__":
    unittest.main(verbosity=2)

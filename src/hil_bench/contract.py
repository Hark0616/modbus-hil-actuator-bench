"""Declarative Modbus register-map contract validator."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
import time
from typing import Any

DEFAULT_REGISTER_MAP_PATH = (
    Path(__file__).resolve().parents[2] / "config" / "register_map.json"
)


@dataclass
class CheckResult:
    """Single validation check outcome."""

    name: str
    suite: str
    passed: bool
    expected: str
    actual: str
    latency_ms: float
    message: str = ""


@dataclass
class ContractReport:
    """Aggregated outcome of a register-map contract validation run."""

    device_name: str
    unit_id: int
    checks: list[CheckResult] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        return bool(self.checks) and all(c.passed for c in self.checks)

    @property
    def passed_count(self) -> int:
        return sum(1 for c in self.checks if c.passed)

    @property
    def failed_count(self) -> int:
        return sum(1 for c in self.checks if not c.passed)


def load_register_map(path: str | Path | None = None) -> dict[str, Any]:
    """Load the declarative JSON register contract."""
    target = Path(path) if path is not None else DEFAULT_REGISTER_MAP_PATH
    with target.open("r", encoding="utf-8") as fh:
        return json.load(fh)


class ContractValidator:
    """Validates a live Modbus device against ``config/register_map.json``."""

    # Registers that trigger actuator motion or faults if given non-zero test values
    _SAFE_ZERO_ECHO_REGS = {"command_word", "fault_reset", "fault_inject"}

    def __init__(
        self,
        client: Any,
        unit_id: int | None = None,
        register_map_path: str | Path | None = None,
    ) -> None:
        self.client = client
        self.register_map = load_register_map(register_map_path)
        device_cfg = self.register_map.get("device", {})
        self.device_name = str(device_cfg.get("name", "Modbus Actuator"))
        self.unit_id = (
            int(unit_id)
            if unit_id is not None
            else int(device_cfg.get("unit_id", 1))
        )

    def _read_ir(self, address: int) -> tuple[int | None, float, str]:
        t0 = time.perf_counter()
        try:
            resp = self.client.read_input_registers(
                address, count=1, device_id=self.unit_id
            )
            dt_ms = (time.perf_counter() - t0) * 1000.0
            if resp.isError() or not getattr(resp, "registers", None):
                return None, dt_ms, f"Modbus error response: {resp}"
            return int(resp.registers[0]), dt_ms, ""
        except Exception as exc:
            dt_ms = (time.perf_counter() - t0) * 1000.0
            return None, dt_ms, f"Exception: {exc}"

    def _read_hr(self, address: int) -> tuple[int | None, float, str]:
        t0 = time.perf_counter()
        try:
            resp = self.client.read_holding_registers(
                address, count=1, device_id=self.unit_id
            )
            dt_ms = (time.perf_counter() - t0) * 1000.0
            if resp.isError() or not getattr(resp, "registers", None):
                return None, dt_ms, f"Modbus error response: {resp}"
            return int(resp.registers[0]), dt_ms, ""
        except Exception as exc:
            dt_ms = (time.perf_counter() - t0) * 1000.0
            return None, dt_ms, f"Exception: {exc}"

    def _write_hr(self, address: int, value: int) -> tuple[bool, float, str]:
        t0 = time.perf_counter()
        try:
            resp = self.client.write_register(
                address, value, device_id=self.unit_id
            )
            dt_ms = (time.perf_counter() - t0) * 1000.0
            if resp.isError():
                return False, dt_ms, f"Modbus write error: {resp}"
            return True, dt_ms, ""
        except Exception as exc:
            dt_ms = (time.perf_counter() - t0) * 1000.0
            return False, dt_ms, f"Exception: {exc}"

    def validate(self) -> ContractReport:
        """Execute input register bounds, expected IDs, and RW round-trip checks."""
        report = ContractReport(device_name=self.device_name, unit_id=self.unit_id)

        # 1. Input Registers (RO bounds + expected values)
        for spec in self.register_map.get("input_registers", []):
            addr = int(spec["address"])
            name = str(spec["name"])
            min_v = int(spec["min"])
            max_v = int(spec["max"])

            val, dt_ms, err = self._read_ir(addr)
            if val is None:
                report.checks.append(
                    CheckResult(
                        name=f"ir.{name}.bounds",
                        suite="contract",
                        passed=False,
                        expected=f"[{min_v}, {max_v}]",
                        actual="READ_ERROR",
                        latency_ms=dt_ms,
                        message=err,
                    )
                )
                continue

            in_bounds = min_v <= val <= max_v
            report.checks.append(
                CheckResult(
                    name=f"ir.{name}.bounds",
                    suite="contract",
                    passed=in_bounds,
                    expected=f"[{min_v}, {max_v}]",
                    actual=str(val),
                    latency_ms=dt_ms,
                    message="" if in_bounds else f"{name}={val} outside [{min_v}, {max_v}]",
                )
            )

            if "expected" in spec:
                expected_val = int(spec["expected"])
                matched = val == expected_val
                report.checks.append(
                    CheckResult(
                        name=f"ir.{name}.expected",
                        suite="contract",
                        passed=matched,
                        expected=str(expected_val),
                        actual=str(val),
                        latency_ms=dt_ms,
                        message="" if matched else f"Expected {name}={expected_val}, got {val}",
                    )
                )

        # 2. Holding Registers (bounds + RW roundtrip with safe restoration)
        saved_hr: dict[int, int] = {}
        hr_specs = self.register_map.get("holding_registers", [])
        try:
            for spec in hr_specs:
                addr = int(spec["address"])
                name = str(spec["name"])
                min_v = int(spec["min"])
                max_v = int(spec["max"])

                val, dt_ms, err = self._read_hr(addr)
                if val is None:
                    report.checks.append(
                        CheckResult(
                            name=f"hr.{name}.bounds",
                            suite="contract",
                            passed=False,
                            expected=f"[{min_v}, {max_v}]",
                            actual="READ_ERROR",
                            latency_ms=dt_ms,
                            message=err,
                        )
                    )
                    continue

                saved_hr[addr] = val
                in_bounds = min_v <= val <= max_v
                report.checks.append(
                    CheckResult(
                        name=f"hr.{name}.bounds",
                        suite="contract",
                        passed=in_bounds,
                        expected=f"[{min_v}, {max_v}]",
                        actual=str(val),
                        latency_ms=dt_ms,
                        message="" if in_bounds else f"{name}={val} outside [{min_v}, {max_v}]",
                    )
                )

                if spec.get("access", "RW") == "RW":
                    if name in self._SAFE_ZERO_ECHO_REGS:
                        test_val = 0
                    else:
                        candidate_a = min_v + max(1, (max_v - min_v) // 3)
                        candidate_b = min_v + max(1, (max_v - min_v) // 2)
                        test_val = candidate_a if val != candidate_a else candidate_b

                    ok_w, dt_w, err_w = self._write_hr(addr, test_val)
                    if not ok_w:
                        report.checks.append(
                            CheckResult(
                                name=f"hr.{name}.rw_roundtrip",
                                suite="contract",
                                passed=False,
                                expected=str(test_val),
                                actual="WRITE_ERROR",
                                latency_ms=dt_w,
                                message=err_w,
                            )
                        )
                        continue

                    read_back, dt_r, err_r = self._read_hr(addr)
                    total_dt = dt_w + dt_r
                    if read_back is None:
                        report.checks.append(
                            CheckResult(
                                name=f"hr.{name}.rw_roundtrip",
                                suite="contract",
                                passed=False,
                                expected=str(test_val),
                                actual="READ_ERROR",
                                latency_ms=total_dt,
                                message=err_r,
                            )
                        )
                    else:
                        matched = read_back == test_val
                        report.checks.append(
                            CheckResult(
                                name=f"hr.{name}.rw_roundtrip",
                                suite="contract",
                                passed=matched,
                                expected=str(test_val),
                                actual=str(read_back),
                                latency_ms=total_dt,
                                message="" if matched else f"Write {test_val} read back {read_back}",
                            )
                        )
        finally:
            for addr, orig_val in saved_hr.items():
                self._write_hr(addr, orig_val)

        return report

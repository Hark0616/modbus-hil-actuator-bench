"""CLI HIL test runner: contract, interop sweep, endurance cycles, and fault recovery."""

from __future__ import annotations

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
from pathlib import Path
import sys
import time
from typing import Any
import xml.etree.ElementTree as ET

from pymodbus.client import ModbusSerialClient, ModbusTcpClient
from pymodbus.exceptions import ModbusException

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
    HR_COMMAND_WORD,
    HR_DEADBAND,
    HR_FAULT_INJECT,
    HR_FAULT_RESET,
    HR_RAMP_RATE,
    HR_SETPOINT_PCT_X100,
    IR_ACTUAL_POS_X100,
    IR_FAULT_FLAGS,
    IR_FSM_STATE,
    IR_MOTOR_CURRENT_MA,
)
from hil_bench.contract import CheckResult, ContractValidator
from hil_bench.storage import HilStorage

ENDURANCE_SEQUENCE = (10000, 5000, 0)


def _create_client(
    host: str,
    port: int,
    timeout: float,
    retries: int = 1,
    serial_port: str | None = None,
    baudrate: int = 19200,
) -> Any:
    if serial_port:
        return ModbusSerialClient(
            port=serial_port,
            baudrate=baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=timeout,
            retries=retries,
        )
    return ModbusTcpClient(host=host, port=port, timeout=timeout, retries=retries)


def _read_ir_block(client: Any, unit_id: int) -> tuple[list[int] | None, float, str]:
    t0 = time.perf_counter()
    try:
        resp = client.read_input_registers(0, count=6, device_id=unit_id)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if resp.isError() or len(getattr(resp, "registers", [])) < 6:
            return None, dt_ms, f"IR read error: {resp}"
        return [int(v) for v in resp.registers[:6]], dt_ms, ""
    except (ModbusException, OSError, TimeoutError) as exc:
        dt_ms = (time.perf_counter() - t0) * 1000.0
        return None, dt_ms, str(exc)


def _write_hr(
    client: Any, unit_id: int, address: int, value: int
) -> tuple[bool, float, str]:
    t0 = time.perf_counter()
    try:
        resp = client.write_register(address, value, device_id=unit_id)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if resp.isError():
            return False, dt_ms, f"HR write error @ {address}: {resp}"
        return True, dt_ms, ""
    except (ModbusException, OSError, TimeoutError) as exc:
        dt_ms = (time.perf_counter() - t0) * 1000.0
        return False, dt_ms, str(exc)


def _run_interop_sweep(
    client: Any,
    host: str,
    port: int,
    unit_id: int,
    serial_port: str | None,
    baudrate: int,
    has_delay_fault: bool,
) -> list[CheckResult]:
    results: list[CheckResult] = []

    # 1. Baseline read with nominal timeout
    regs, dt_ms, err = _read_ir_block(client, unit_id)
    results.append(
        CheckResult(
            name="interop.baseline_read",
            suite="interop",
            passed=regs is not None,
            expected="6 input registers",
            actual="6 registers" if regs is not None else "ERROR",
            latency_ms=dt_ms,
            message=err,
        )
    )

    if not has_delay_fault:
        return results

    # 2. Inject 250ms communication delay fault
    ok_inj, dt_inj, err_inj = _write_hr(client, unit_id, HR_FAULT_INJECT, FAULT_DELAY_MS)
    results.append(
        CheckResult(
            name="interop.inject_delay_fault",
            suite="interop",
            passed=ok_inj,
            expected="write OK",
            actual="OK" if ok_inj else "ERROR",
            latency_ms=dt_inj,
            message=err_inj,
        )
    )

    try:
        # 2a. Short-timeout client (50ms, 0 retries) must fail/time out on 250ms delay
        short_client = _create_client(
            host=host,
            port=port,
            timeout=0.05,
            retries=0,
            serial_port=serial_port,
            baudrate=baudrate,
        )
        try:
            short_client.connect()
            s_regs, s_dt, s_err = _read_ir_block(short_client, unit_id)
            timed_out = s_regs is None
            results.append(
                CheckResult(
                    name="interop.short_timeout_rejected",
                    suite="interop",
                    passed=timed_out,
                    expected="timeout/error",
                    actual="timeout" if timed_out else "unexpected_success",
                    latency_ms=s_dt,
                    message="" if timed_out else f"Expected timeout, got {s_regs}",
                )
            )
        finally:
            short_client.close()

        # 2b. Retry-tolerant client (800ms, 2 retries) succeeds under 250ms delay
        retry_client = _create_client(
            host=host,
            port=port,
            timeout=0.8,
            retries=2,
            serial_port=serial_port,
            baudrate=baudrate,
        )
        try:
            retry_client.connect()
            r_regs, r_dt, r_err = _read_ir_block(retry_client, unit_id)
            delay_flagged = (
                r_regs is not None and (r_regs[IR_FAULT_FLAGS] & FLAG_DELAY_MS) != 0
            )
            passed_retry = r_regs is not None and delay_flagged
            results.append(
                CheckResult(
                    name="interop.tolerant_client_recovers",
                    suite="interop",
                    passed=passed_retry,
                    expected="read OK with DELAY flag",
                    actual=(
                        f"flags=0x{r_regs[IR_FAULT_FLAGS]:02x}"
                        if r_regs is not None
                        else "ERROR"
                    ),
                    latency_ms=r_dt,
                    message=r_err,
                )
            )
        finally:
            retry_client.close()
    finally:
        ok_clr, dt_clr, err_clr = _write_hr(client, unit_id, HR_FAULT_INJECT, FAULT_NONE)
        time.sleep(0.05)
        regs_after, dt_after, err_after = _read_ir_block(client, unit_id)
        cleared = (
            ok_clr
            and regs_after is not None
            and (regs_after[IR_FAULT_FLAGS] & FLAG_DELAY_MS) == 0
        )
        results.append(
            CheckResult(
                name="interop.clear_delay_fault",
                suite="interop",
                passed=cleared,
                expected="DELAY flag cleared",
                actual=(
                    f"flags=0x{regs_after[IR_FAULT_FLAGS]:02x}"
                    if regs_after is not None
                    else "ERROR"
                ),
                latency_ms=dt_clr + dt_after,
                message=err_clr or err_after,
            )
        )

    return results


def _run_endurance_cycles(
    client: Any,
    unit_id: int,
    cycles: int,
    storage: HilStorage,
    run_id: int,
    ramp_rate: int = 500,
    deadband: int = 50,
    step_timeout_s: float = 3.0,
) -> tuple[list[CheckResult], list[dict[str, Any]]]:
    results: list[CheckResult] = []
    cycle_rows: list[dict[str, Any]] = []

    _write_hr(client, unit_id, HR_FAULT_INJECT, FAULT_NONE)
    _write_hr(client, unit_id, HR_FAULT_RESET, 0)
    _write_hr(client, unit_id, HR_RAMP_RATE, ramp_rate)
    _write_hr(client, unit_id, HR_DEADBAND, deadband)
    _write_hr(client, unit_id, HR_COMMAND_WORD, CMD_MOVE)

    for cycle_idx in range(1, cycles + 1):
        for target in ENDURANCE_SEQUENCE:
            t_start = time.perf_counter()
            ok_sp, _, err_sp = _write_hr(
                client, unit_id, HR_SETPOINT_PCT_X100, target
            )
            ok_cmd, _, err_cmd = _write_hr(client, unit_id, HR_COMMAND_WORD, CMD_MOVE)

            actual = -1
            fsm = -1
            settled = False
            last_err = err_sp or err_cmd

            if ok_sp and ok_cmd:
                deadline = time.monotonic() + step_timeout_s
                while time.monotonic() < deadline:
                    regs, _, r_err = _read_ir_block(client, unit_id)
                    if regs is None:
                        last_err = r_err
                        time.sleep(0.02)
                        continue
                    actual = regs[IR_ACTUAL_POS_X100]
                    fsm = regs[IR_FSM_STATE]
                    if abs(actual - target) <= deadband and fsm == FSM_HOLDING:
                        settled = True
                        break
                    time.sleep(0.02)

            settle_ms = (time.perf_counter() - t_start) * 1000.0
            error_x100 = abs(actual - target) if actual >= 0 else 99999
            passed = settled and error_x100 <= deadband

            storage.record_cycle(
                run_id=run_id,
                cycle_index=cycle_idx,
                target_pct_x100=target,
                actual_pct_x100=actual,
                error_pct_x100=error_x100,
                settle_time_ms=settle_ms,
                passed=passed,
            )
            cycle_rows.append(
                {
                    "cycle": cycle_idx,
                    "target": target,
                    "actual": actual,
                    "error": error_x100,
                    "settle_ms": settle_ms,
                    "passed": passed,
                }
            )
            results.append(
                CheckResult(
                    name=f"endurance.cycle_{cycle_idx}.target_{target}",
                    suite="endurance",
                    passed=passed,
                    expected=f"{target} +/- {deadband} (HOLDING)",
                    actual=f"{actual} (fsm={fsm})",
                    latency_ms=settle_ms,
                    message="" if passed else (last_err or "Did not settle within timeout"),
                )
            )

    _write_hr(client, unit_id, HR_COMMAND_WORD, CMD_IDLE)
    return results, cycle_rows


def _run_fault_recovery(
    client: Any,
    unit_id: int,
    storage: HilStorage,
    run_id: int,
) -> tuple[list[CheckResult], list[dict[str, Any]]]:
    results: list[CheckResult] = []
    fault_rows: list[dict[str, Any]] = []

    # Scenario 1: Overcurrent fault injection and reset recovery
    t0 = time.perf_counter()
    _write_hr(client, unit_id, HR_FAULT_RESET, 0)
    _write_hr(client, unit_id, HR_FAULT_INJECT, FAULT_OVERCURRENT)

    detected = False
    det_flags = 0
    det_fsm = 0
    det_current = 0
    deadline = time.monotonic() + 0.8
    while time.monotonic() < deadline:
        regs, _, _ = _read_ir_block(client, unit_id)
        if regs is not None:
            det_fsm = regs[IR_FSM_STATE]
            det_flags = regs[IR_FAULT_FLAGS]
            det_current = regs[IR_MOTOR_CURRENT_MA]
            if (
                det_fsm == FSM_FAULT
                and (det_flags & FLAG_OVERCURRENT) != 0
                and det_current >= 3000
            ):
                detected = True
                break
        time.sleep(0.02)

    _write_hr(client, unit_id, HR_FAULT_RESET, 1)
    recovered = False
    deadline = time.monotonic() + 0.8
    while time.monotonic() < deadline:
        regs, _, _ = _read_ir_block(client, unit_id)
        if regs is not None:
            if regs[IR_FSM_STATE] != FSM_FAULT and regs[IR_FAULT_FLAGS] == 0:
                recovered = True
                break
        time.sleep(0.02)
    _write_hr(client, unit_id, HR_FAULT_RESET, 0)
    dt_oc_ms = (time.perf_counter() - t0) * 1000.0

    oc_passed = detected and recovered
    details_oc = f"current={det_current}mA, fsm={det_fsm}, flags=0x{det_flags:02x}"
    storage.record_fault(
        run_id=run_id,
        fault_type="OVERCURRENT",
        injected_code=FAULT_OVERCURRENT,
        detected_flags=det_flags,
        detected_fsm=det_fsm,
        recovery_passed=oc_passed,
        latency_ms=dt_oc_ms,
        details=details_oc,
    )
    fault_rows.append(
        {
            "fault_type": "OVERCURRENT",
            "detected": detected,
            "recovered": recovered,
            "latency_ms": dt_oc_ms,
            "details": details_oc,
        }
    )
    results.append(
        CheckResult(
            name="fault_recovery.overcurrent",
            suite="fault_recovery",
            passed=oc_passed,
            expected="FAULT(0x02) -> IDLE(0x00)",
            actual=f"detected={detected}, recovered={recovered}",
            latency_ms=dt_oc_ms,
            message=details_oc,
        )
    )

    # Scenario 2: Stuck valve fault injection and reset recovery
    t0 = time.perf_counter()
    start_regs, _, _ = _read_ir_block(client, unit_id)
    start_pos = start_regs[IR_ACTUAL_POS_X100] if start_regs is not None else 0
    target_pos = 8000 if start_pos < 4000 else 1000

    _write_hr(client, unit_id, HR_FAULT_RESET, 0)
    _write_hr(client, unit_id, HR_FAULT_INJECT, FAULT_STUCK_VALVE)
    _write_hr(client, unit_id, HR_SETPOINT_PCT_X100, target_pos)
    _write_hr(client, unit_id, HR_COMMAND_WORD, CMD_MOVE)

    detected_stuck = False
    stayed_stuck = False
    det_flags = 0
    det_fsm = 0
    end_pos = start_pos
    deadline = time.monotonic() + 1.2
    while time.monotonic() < deadline:
        regs, _, _ = _read_ir_block(client, unit_id)
        if regs is not None:
            end_pos = regs[IR_ACTUAL_POS_X100]
            det_fsm = regs[IR_FSM_STATE]
            det_flags = regs[IR_FAULT_FLAGS]
            if det_fsm == FSM_FAULT and (det_flags & FLAG_STUCK_VALVE) != 0:
                detected_stuck = True
                stayed_stuck = abs(end_pos - start_pos) <= 50
                break
        time.sleep(0.02)

    _write_hr(client, unit_id, HR_FAULT_RESET, 1)
    recovered_stuck = False
    deadline = time.monotonic() + 0.8
    while time.monotonic() < deadline:
        regs, _, _ = _read_ir_block(client, unit_id)
        if regs is not None:
            if regs[IR_FSM_STATE] != FSM_FAULT and regs[IR_FAULT_FLAGS] == 0:
                recovered_stuck = True
                break
        time.sleep(0.02)

    _write_hr(client, unit_id, HR_FAULT_RESET, 0)
    _write_hr(client, unit_id, HR_SETPOINT_PCT_X100, 0)
    _write_hr(client, unit_id, HR_COMMAND_WORD, CMD_IDLE)
    dt_sv_ms = (time.perf_counter() - t0) * 1000.0

    sv_passed = detected_stuck and stayed_stuck and recovered_stuck
    details_sv = (
        f"start_pos={start_pos}, end_pos={end_pos}, fsm={det_fsm}, flags=0x{det_flags:02x}"
    )
    storage.record_fault(
        run_id=run_id,
        fault_type="STUCK_VALVE",
        injected_code=FAULT_STUCK_VALVE,
        detected_flags=det_flags,
        detected_fsm=det_fsm,
        recovery_passed=sv_passed,
        latency_ms=dt_sv_ms,
        details=details_sv,
    )
    fault_rows.append(
        {
            "fault_type": "STUCK_VALVE",
            "detected": detected_stuck and stayed_stuck,
            "recovered": recovered_stuck,
            "latency_ms": dt_sv_ms,
            "details": details_sv,
        }
    )
    results.append(
        CheckResult(
            name="fault_recovery.stuck_valve",
            suite="fault_recovery",
            passed=sv_passed,
            expected="FAULT(0x01, stuck) -> IDLE(0x00)",
            actual=f"detected={detected_stuck}, stuck={stayed_stuck}, recovered={recovered_stuck}",
            latency_ms=dt_sv_ms,
            message=details_sv,
        )
    )

    return results, fault_rows


def write_junit_xml(
    junit_path: str | Path,
    checks: list[CheckResult],
    suite_name: str = "modbus-hil-actuator-bench",
) -> None:
    """Serialize HIL check outcomes into standard JUnit XML format."""
    path = Path(junit_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    total_time_s = sum(c.latency_ms for c in checks) / 1000.0
    failures = sum(1 for c in checks if not c.passed)

    root = ET.Element("testsuites")
    suite_el = ET.SubElement(
        root,
        "testsuite",
        attrib={
            "name": suite_name,
            "tests": str(len(checks)),
            "failures": str(failures),
            "errors": "0",
            "time": f"{total_time_s:.4f}",
        },
    )

    for chk in checks:
        tc = ET.SubElement(
            suite_el,
            "testcase",
            attrib={
                "classname": f"hil_bench.{chk.suite}",
                "name": chk.name,
                "time": f"{chk.latency_ms / 1000.0:.4f}",
            },
        )
        if not chk.passed:
            fail_el = ET.SubElement(
                tc,
                "failure",
                attrib={
                    "message": chk.message or f"Expected {chk.expected}, got {chk.actual}",
                    "type": "AssertionError",
                },
            )
            fail_el.text = (
                f"suite={chk.suite} check={chk.name} "
                f"expected={chk.expected} actual={chk.actual} detail={chk.message}"
            )

    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)


def write_markdown_report(
    report_path: str | Path,
    summary: dict[str, Any],
    checks: list[CheckResult],
    cycle_rows: list[dict[str, Any]],
    fault_rows: list[dict[str, Any]],
) -> None:
    """Write a human-readable Markdown HIL verification report."""
    path = Path(report_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    generated_at = datetime.now(timezone.utc).isoformat(timespec="seconds")
    lines: list[str] = [
        "# Modbus HIL Actuator Bench Report",
        "",
        f"- **Generated (UTC):** {generated_at}",
        f"- **Target:** `{summary['target']}`",
        f"- **Status:** **{summary['status']}**",
        "",
        "## Summary Metrics",
        "",
        "| Metric | Value |",
        "| --- | --- |",
        f"| Total Checks | {summary['total_checks']} |",
        f"| Passed | {summary['passed_checks']} |",
        f"| Failed | {summary['failed_checks']} |",
        f"| Pass Rate | {summary['pass_rate']:.2f}% |",
        f"| Avg Check Latency | {summary['avg_latency_ms']:.3f} ms |",
        f"| P95 Check Latency | {summary['p95_latency_ms']:.3f} ms |",
        f"| Endurance Step Transitions | {summary['cycle_steps_recorded']} |",
        f"| Fault Scenarios | {summary['fault_scenarios_recorded']} |",
        "",
        "## Endurance Step Cycles (`0% -> 100% -> 50% -> 0%`)",
        "",
        "| Cycle | Target (% x100) | Actual (% x100) | Error (% x100) | Settle Time (ms) | Result |",
        "| ---: | ---: | ---: | ---: | ---: | :---: |",
    ]

    for row in cycle_rows:
        status_str = "PASS" if row["passed"] else "FAIL"
        lines.append(
            f"| {row['cycle']} | {row['target']} | {row['actual']} | "
            f"{row['error']} | {row['settle_ms']:.1f} | {status_str} |"
        )

    lines.extend(
        [
            "",
            "## Fault Injection & Recovery",
            "",
            "| Fault Scenario | Detected | Recovered | Duration (ms) | Details |",
            "| --- | :---: | :---: | ---: | --- |",
        ]
    )
    for row in fault_rows:
        lines.append(
            f"| {row['fault_type']} | {'PASS' if row['detected'] else 'FAIL'} | "
            f"{'PASS' if row['recovered'] else 'FAIL'} | {row['latency_ms']:.1f} | {row['details']} |"
        )

    lines.extend(
        [
            "",
            "## All Executed Checks",
            "",
            "| Suite | Check | Expected | Actual | Latency (ms) | Result |",
            "| --- | --- | --- | --- | ---: | :---: |",
        ]
    )
    for chk in checks:
        lines.append(
            f"| {chk.suite} | `{chk.name}` | `{chk.expected}` | `{chk.actual}` | "
            f"{chk.latency_ms:.2f} | {'PASS' if chk.passed else 'FAIL'} |"
        )

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_bench(
    host: str = "127.0.0.1",
    port: int = 0,
    use_sim: bool | None = None,
    unit_id: int = 1,
    cycles: int = 4,
    db_path: str | Path = "reports/hil_bench.db",
    report_path: str | Path = "reports/hil_report.md",
    junit_path: str | Path = "reports/junit.xml",
    register_map_path: str | Path | None = None,
    serial_port: str | None = None,
    baudrate: int = 19200,
    timeout: float = 1.5,
) -> tuple[int, dict[str, Any]]:
    """Run the full HIL bench suite and emit SQLite, Markdown, and JUnit outputs."""
    if use_sim is None:
        use_sim = serial_port is None and port == 0

    sim_ctx = (
        ActuatorSimulator(host=host, port=port)
        if use_sim
        else nullcontext(None)
    )

    with sim_ctx as sim:
        effective_port = sim.port if sim is not None else port
        target_label = (
            f"rtu://{serial_port}@{baudrate} (unit {unit_id})"
            if serial_port
            else f"tcp://{host}:{effective_port} (unit {unit_id})"
        )

        client = _create_client(
            host=host,
            port=effective_port,
            timeout=timeout,
            retries=1,
            serial_port=serial_port,
            baudrate=baudrate,
        )
        if not client.connect():
            raise ConnectionError(f"Unable to connect to Modbus target {target_label}")

        all_checks: list[CheckResult] = []
        cycle_rows: list[dict[str, Any]] = []
        fault_rows: list[dict[str, Any]] = []

        try:
            with HilStorage(db_path) as storage:
                run_id = storage.start_run(target=target_label, cycles_requested=cycles)

                # (a) Register-map contract suite
                contract_report = ContractValidator(
                    client=client,
                    unit_id=unit_id,
                    register_map_path=register_map_path,
                ).validate()
                all_checks.extend(contract_report.checks)

                # (b) Timeout / retry interoperability sweep
                interop_checks = _run_interop_sweep(
                    client=client,
                    host=host,
                    port=effective_port,
                    unit_id=unit_id,
                    serial_port=serial_port,
                    baudrate=baudrate,
                    has_delay_fault=(sim is not None),
                )
                all_checks.extend(interop_checks)

                # (c) Endurance step cycles (0% -> 100% -> 50% -> 0%)
                endurance_checks, cycle_rows = _run_endurance_cycles(
                    client=client,
                    unit_id=unit_id,
                    cycles=cycles,
                    storage=storage,
                    run_id=run_id,
                )
                all_checks.extend(endurance_checks)

                # (d) Fault injection & reset recovery
                fault_checks, fault_rows = _run_fault_recovery(
                    client=client,
                    unit_id=unit_id,
                    storage=storage,
                    run_id=run_id,
                )
                all_checks.extend(fault_checks)

                for chk in all_checks:
                    storage.record_check(
                        run_id=run_id,
                        suite=chk.suite,
                        name=chk.name,
                        passed=chk.passed,
                        expected=chk.expected,
                        actual=chk.actual,
                        latency_ms=chk.latency_ms,
                        message=chk.message,
                    )

                summary = storage.finish_run(run_id)
        finally:
            client.close()

        write_markdown_report(report_path, summary, all_checks, cycle_rows, fault_rows)
        write_junit_xml(junit_path, all_checks)

        exit_code = 0 if summary["failed_checks"] == 0 else 1
        return exit_code, summary


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hil-bench",
        description="Modbus HIL Valve Actuator Test Bench Runner",
    )
    parser.add_argument("--host", default="127.0.0.1", help="Modbus TCP host")
    parser.add_argument(
        "--port",
        type=int,
        default=0,
        help="Modbus TCP port (0 starts built-in simulator on ephemeral port)",
    )
    parser.add_argument(
        "--sim",
        action="store_true",
        help="Force built-in Modbus TCP actuator simulator",
    )
    parser.add_argument("--unit-id", type=int, default=1, help="Modbus slave/unit ID")
    parser.add_argument(
        "--cycles",
        type=int,
        default=4,
        help="Number of 0%% -> 100%% -> 50%% -> 0%% endurance cycles",
    )
    parser.add_argument(
        "--db",
        default="reports/hil_bench.db",
        help="Output SQLite database path",
    )
    parser.add_argument(
        "--report",
        default="reports/hil_report.md",
        help="Output Markdown report path",
    )
    parser.add_argument(
        "--junit",
        default="reports/junit.xml",
        help="Output JUnit XML report path",
    )
    parser.add_argument(
        "--register-map",
        default=None,
        help="Optional custom path to register_map.json",
    )
    parser.add_argument(
        "--serial-port",
        default=None,
        help="RS-485 RTU serial port (e.g. /dev/ttyUSB0) for hardware bench mode",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=19200,
        help="Serial baudrate for RS-485 RTU hardware bench mode",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=1.5,
        help="Default Modbus client timeout in seconds",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    use_sim = True if args.sim else (args.serial_port is None and args.port == 0)
    exit_code, summary = run_bench(
        host=args.host,
        port=args.port,
        use_sim=use_sim,
        unit_id=args.unit_id,
        cycles=args.cycles,
        db_path=args.db,
        report_path=args.report,
        junit_path=args.junit,
        register_map_path=args.register_map,
        serial_port=args.serial_port,
        baudrate=args.baudrate,
        timeout=args.timeout,
    )
    print(
        f"[hil-bench] status={summary['status']} "
        f"checks={summary['passed_checks']}/{summary['total_checks']} "
        f"pass_rate={summary['pass_rate']:.2f}% "
        f"avg_ms={summary['avg_latency_ms']:.2f} "
        f"p95_ms={summary['p95_latency_ms']:.2f}"
    )
    return exit_code


if __name__ == "__main__":
    sys.exit(main())

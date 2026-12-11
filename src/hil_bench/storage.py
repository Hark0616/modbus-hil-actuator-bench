"""SQLite persistence and latency statistics for HIL test runs."""

from __future__ import annotations

from datetime import datetime, timezone
import math
from pathlib import Path
import sqlite3
from typing import Any


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def compute_percentile(values: list[float], percentile: float) -> float:
    """Compute a linear-interpolated percentile (0..100) for a list of floats."""
    if not values:
        return 0.0
    ordered = sorted(values)
    if len(ordered) == 1:
        return float(ordered[0])
    rank = (percentile / 100.0) * (len(ordered) - 1)
    low = int(math.floor(rank))
    high = int(math.ceil(rank))
    if low == high:
        return float(ordered[low])
    weight = rank - low
    return float(ordered[low] * (1.0 - weight) + ordered[high] * weight)


class HilStorage:
    """SQLite telemetry & assertion storage for HIL bench runs."""

    def __init__(self, db_path: str | Path) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._conn = sqlite3.connect(str(self.db_path))
        self._conn.row_factory = sqlite3.Row
        self._init_schema()

    def __enter__(self) -> HilStorage:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None  # type: ignore[assignment]

    def _init_schema(self) -> None:
        cur = self._conn.cursor()
        cur.executescript(
            """
            PRAGMA foreign_keys = ON;

            CREATE TABLE IF NOT EXISTS runs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                started_at TEXT NOT NULL,
                finished_at TEXT,
                target TEXT NOT NULL,
                cycles_requested INTEGER NOT NULL,
                total_checks INTEGER NOT NULL DEFAULT 0,
                passed_checks INTEGER NOT NULL DEFAULT 0,
                failed_checks INTEGER NOT NULL DEFAULT 0,
                pass_rate REAL NOT NULL DEFAULT 0.0,
                avg_latency_ms REAL NOT NULL DEFAULT 0.0,
                p95_latency_ms REAL NOT NULL DEFAULT 0.0,
                status TEXT NOT NULL DEFAULT 'RUNNING'
            );

            CREATE TABLE IF NOT EXISTS cycles (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                run_id INTEGER NOT NULL,
                cycle_index INTEGER NOT NULL,
                target_pct_x100 INTEGER NOT NULL,
                actual_pct_x100 INTEGER NOT NULL,
                error_pct_x100 INTEGER NOT NULL,
                settle_time_ms REAL NOT NULL,
                passed INTEGER NOT NULL,
                FOREIGN KEY (run_id) REFERENCES runs(id) ON DELETE CASCADE
            );

            CREATE TABLE IF NOT EXISTS checks (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                run_id INTEGER NOT NULL,
                suite TEXT NOT NULL,
                name TEXT NOT NULL,
                passed INTEGER NOT NULL,
                expected TEXT NOT NULL,
                actual TEXT NOT NULL,
                latency_ms REAL NOT NULL,
                message TEXT NOT NULL DEFAULT '',
                FOREIGN KEY (run_id) REFERENCES runs(id) ON DELETE CASCADE
            );

            CREATE TABLE IF NOT EXISTS faults (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                run_id INTEGER NOT NULL,
                fault_type TEXT NOT NULL,
                injected_code INTEGER NOT NULL,
                detected_flags INTEGER NOT NULL,
                detected_fsm INTEGER NOT NULL,
                recovery_passed INTEGER NOT NULL,
                latency_ms REAL NOT NULL,
                details TEXT NOT NULL DEFAULT '',
                FOREIGN KEY (run_id) REFERENCES runs(id) ON DELETE CASCADE
            );
            """
        )
        self._conn.commit()

    def start_run(self, target: str, cycles_requested: int) -> int:
        cur = self._conn.execute(
            """
            INSERT INTO runs (started_at, target, cycles_requested, status)
            VALUES (?, ?, ?, 'RUNNING')
            """,
            (_utc_now_iso(), target, int(cycles_requested)),
        )
        self._conn.commit()
        assert cur.lastrowid is not None
        return int(cur.lastrowid)

    def record_check(
        self,
        run_id: int,
        suite: str,
        name: str,
        passed: bool,
        expected: str,
        actual: str,
        latency_ms: float,
        message: str = "",
    ) -> None:
        self._conn.execute(
            """
            INSERT INTO checks (run_id, suite, name, passed, expected, actual, latency_ms, message)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                run_id,
                suite,
                name,
                1 if passed else 0,
                str(expected),
                str(actual),
                float(latency_ms),
                message,
            ),
        )
        self._conn.commit()

    def record_cycle(
        self,
        run_id: int,
        cycle_index: int,
        target_pct_x100: int,
        actual_pct_x100: int,
        error_pct_x100: int,
        settle_time_ms: float,
        passed: bool,
    ) -> None:
        self._conn.execute(
            """
            INSERT INTO cycles (
                run_id, cycle_index, target_pct_x100, actual_pct_x100,
                error_pct_x100, settle_time_ms, passed
            )
            VALUES (?, ?, ?, ?, ?, ?, ?)
            """,
            (
                run_id,
                int(cycle_index),
                int(target_pct_x100),
                int(actual_pct_x100),
                int(error_pct_x100),
                float(settle_time_ms),
                1 if passed else 0,
            ),
        )
        self._conn.commit()

    def record_fault(
        self,
        run_id: int,
        fault_type: str,
        injected_code: int,
        detected_flags: int,
        detected_fsm: int,
        recovery_passed: bool,
        latency_ms: float,
        details: str = "",
    ) -> None:
        self._conn.execute(
            """
            INSERT INTO faults (
                run_id, fault_type, injected_code, detected_flags,
                detected_fsm, recovery_passed, latency_ms, details
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                run_id,
                fault_type,
                int(injected_code),
                int(detected_flags),
                int(detected_fsm),
                1 if recovery_passed else 0,
                float(latency_ms),
                details,
            ),
        )
        self._conn.commit()

    def finish_run(self, run_id: int) -> dict[str, Any]:
        rows = self._conn.execute(
            "SELECT passed, latency_ms FROM checks WHERE run_id = ?",
            (run_id,),
        ).fetchall()

        total = len(rows)
        passed = sum(1 for r in rows if int(r["passed"]) == 1)
        failed = total - passed
        pass_rate = (passed / total * 100.0) if total > 0 else 0.0
        latencies = [float(r["latency_ms"]) for r in rows]
        avg_lat = sum(latencies) / len(latencies) if latencies else 0.0
        p95_lat = compute_percentile(latencies, 95.0)
        status = "PASSED" if total > 0 and failed == 0 else "FAILED"

        self._conn.execute(
            """
            UPDATE runs
            SET finished_at = ?,
                total_checks = ?,
                passed_checks = ?,
                failed_checks = ?,
                pass_rate = ?,
                avg_latency_ms = ?,
                p95_latency_ms = ?,
                status = ?
            WHERE id = ?
            """,
            (
                _utc_now_iso(),
                total,
                passed,
                failed,
                round(pass_rate, 2),
                round(avg_lat, 3),
                round(p95_lat, 3),
                status,
                run_id,
            ),
        )
        self._conn.commit()
        return self.get_run_summary(run_id)

    def get_run_summary(self, run_id: int) -> dict[str, Any]:
        run_row = self._conn.execute(
            "SELECT * FROM runs WHERE id = ?", (run_id,)
        ).fetchone()
        if run_row is None:
            raise ValueError(f"Run id {run_id} not found")

        cycle_count = self._conn.execute(
            "SELECT COUNT(*) AS cnt FROM cycles WHERE run_id = ?", (run_id,)
        ).fetchone()["cnt"]
        fault_count = self._conn.execute(
            "SELECT COUNT(*) AS cnt FROM faults WHERE run_id = ?", (run_id,)
        ).fetchone()["cnt"]

        summary = dict(run_row)
        summary["cycle_steps_recorded"] = int(cycle_count)
        summary["fault_scenarios_recorded"] = int(fault_count)
        return summary

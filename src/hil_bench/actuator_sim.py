"""Threaded/asyncio Modbus TCP valve actuator simulator for HIL testing."""

from __future__ import annotations

import asyncio
import threading
import time
from typing import Callable

from pymodbus.datastore import (
    ModbusDeviceContext,
    ModbusSequentialDataBlock,
    ModbusServerContext,
)
from pymodbus.server import ModbusTcpServer

# Holding register (HR) 0-based addresses
HR_COMMAND_WORD = 0
HR_SETPOINT_PCT_X100 = 1
HR_RAMP_RATE = 2
HR_DEADBAND = 3
HR_FAULT_RESET = 4
HR_FAULT_INJECT = 5

# Input register (IR) 0-based addresses
IR_ACTUAL_POS_X100 = 0
IR_MOTOR_CURRENT_MA = 1
IR_BOARD_TEMP_DC = 2
IR_FSM_STATE = 3
IR_FAULT_FLAGS = 4
IR_FW_VERSION = 5

# Command codes (HR[0])
CMD_IDLE = 0
CMD_MOVE = 1
CMD_CALIBRATE = 2
CMD_SAFE_STOP = 3

# FSM states (IR[3])
FSM_IDLE = 0
FSM_MOVING = 1
FSM_HOLDING = 2
FSM_CALIBRATING = 3
FSM_FAULT = 4
FSM_SAFE_STOP = 5

# Fault injection modes (HR[5])
FAULT_NONE = 0
FAULT_STUCK_VALVE = 1
FAULT_OVERCURRENT = 2
FAULT_DELAY_MS = 3

# Fault flag bitmask (IR[4])
FLAG_STUCK_VALVE = 0x01
FLAG_OVERCURRENT = 0x02
FLAG_DELAY_MS = 0x04


class _LockedDataBlock(ModbusSequentialDataBlock):
    """Thread-safe data block compatible across pymodbus 3.x with delay hook."""

    def __init__(
        self,
        address: int,
        values: list[int],
        lock: threading.RLock,
        delay_provider: Callable[[], float] | None = None,
    ) -> None:
        self._base_address = int(address)
        self._regs: list[int] = [int(v) for v in values]
        self._lock = lock
        self._delay_provider = delay_provider
        super().__init__(address, list(values))

    def validate(self, address: int, count: int = 1) -> bool:
        start = address - self._base_address
        return start >= 0 and (start + count) <= len(self._regs)

    def _maybe_delay(self) -> None:
        if self._delay_provider is not None:
            delay_s = self._delay_provider()
            if delay_s > 0:
                time.sleep(delay_s)

    def getValues(self, address: int, count: int = 1):
        self._maybe_delay()
        with self._lock:
            start = address - self._base_address
            return list(self._regs[start : start + count])

    def setValues(self, address: int, values):
        self._maybe_delay()
        with self._lock:
            start = address - self._base_address
            vals = [int(v) for v in values]
            self._regs[start : start + len(vals)] = vals

    def direct_get(self, index: int) -> int:
        with self._lock:
            return int(self._regs[index])

    def direct_get_all(self) -> list[int]:
        with self._lock:
            return list(self._regs)

    def direct_set(self, index: int, value: int) -> None:
        with self._lock:
            self._regs[index] = int(value)

    @property
    def regs(self) -> list[int]:
        """Direct reference to backing register list (caller must hold self._lock)."""
        return self._regs


class ActuatorSimulator:
    """Modbus TCP industrial valve actuator simulator with physics & fault FSM.

    Supports ``with ActuatorSimulator(host="127.0.0.1", port=0) as sim:`` for
    deterministic, zero-leak lifecycle management in tests and CI pipelines.
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 0,
        tick_interval_s: float = 0.02,
        fw_version: int = 204,
        fault_delay_ms: int = 250,
        stuck_timeout_s: float = 0.25,
    ) -> None:
        self.host = host
        self.requested_port = port
        self.port = port
        self.tick_interval_s = tick_interval_s
        self.fw_version = fw_version
        self.fault_delay_ms = fault_delay_ms
        self.stuck_timeout_s = stuck_timeout_s

        self._lock = threading.RLock()
        self._stop_event = threading.Event()

        # Note: pymodbus ModbusDeviceContext adds +1 before calling block.getValues/setValues,
        # so initializing ModbusSequentialDataBlock at base address 1 maps client address 0 -> values[0].
        initial_hr = [CMD_IDLE, 0, 500, 50, 0, FAULT_NONE]
        initial_ir = [0, 45, 280, FSM_IDLE, 0, self.fw_version]

        self._hr_block = _LockedDataBlock(
            1, initial_hr, self._lock, delay_provider=self._current_delay_s
        )
        self._ir_block = _LockedDataBlock(
            1, initial_ir, self._lock, delay_provider=self._current_delay_s
        )

        device_ctx = ModbusDeviceContext(hr=self._hr_block, ir=self._ir_block)
        self._server_context = ModbusServerContext(devices=device_ctx, single=True)

        self._loop: asyncio.AbstractEventLoop | None = None
        self._server: ModbusTcpServer | None = None
        self._loop_thread: threading.Thread | None = None
        self._physics_thread: threading.Thread | None = None

        self._prev_fault_reset = 0
        self._stuck_elapsed_s = 0.0
        self._calibrate_ticks = 0
        self._running = False

    def _current_delay_s(self) -> float:
        with self._lock:
            fault_inject = self._hr_block.regs[HR_FAULT_INJECT]
            if fault_inject == FAULT_DELAY_MS:
                return self.fault_delay_ms / 1000.0
        return 0.0

    def __enter__(self) -> ActuatorSimulator:
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    def start(self) -> None:
        """Start the Modbus TCP server and actuator physics thread."""
        if self._running:
            return

        self._stop_event.clear()
        self._loop = asyncio.new_event_loop()

        async def _boot() -> tuple[ModbusTcpServer, int]:
            server = ModbusTcpServer(
                self._server_context,
                address=(self.host, self.requested_port),
            )
            await server.serve_forever(background=True)
            assert server.transport is not None
            sockets = server.transport.sockets
            if not sockets:
                raise RuntimeError("ModbusTcpServer failed to bind listening socket")
            return server, int(sockets[0].getsockname()[1])

        self._server, self.port = self._loop.run_until_complete(_boot())

        self._loop_thread = threading.Thread(
            target=self._run_event_loop,
            name="hil-sim-modbus",
            daemon=True,
        )
        self._loop_thread.start()

        self._physics_thread = threading.Thread(
            target=self._physics_loop,
            name="hil-sim-physics",
            daemon=True,
        )
        self._physics_thread.start()
        self._running = True

    def _run_event_loop(self) -> None:
        assert self._loop is not None
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_forever()
        finally:
            pending = asyncio.all_tasks(self._loop)
            for task in pending:
                task.cancel()
            if pending:
                self._loop.run_until_complete(
                    asyncio.gather(*pending, return_exceptions=True)
                )
            self._loop.run_until_complete(self._loop.shutdown_asyncgens())
            self._loop.close()

    def stop(self) -> None:
        """Gracefully stop physics loop, Modbus TCP server, and event loop."""
        if not self._running:
            return

        self._stop_event.set()
        if self._physics_thread is not None:
            self._physics_thread.join(timeout=2.0)
            self._physics_thread = None

        if self._server is not None and self._loop is not None and self._loop.is_running():
            fut = asyncio.run_coroutine_threadsafe(self._server.shutdown(), self._loop)
            try:
                fut.result(timeout=2.0)
            except Exception:
                pass
            self._loop.call_soon_threadsafe(self._loop.stop)

        if self._loop_thread is not None:
            self._loop_thread.join(timeout=2.0)
            self._loop_thread = None

        self._server = None
        self._loop = None
        self._running = False

    def _physics_loop(self) -> None:
        last_time = time.monotonic()
        while not self._stop_event.wait(self.tick_interval_s):
            now = time.monotonic()
            dt = max(0.001, now - last_time)
            last_time = now
            self.step_physics(dt)

    def step_physics(self, dt: float) -> None:
        """Advance actuator kinematics, current draw, temperature, and fault FSM."""
        with self._lock:
            hr = self._hr_block.regs
            ir = self._ir_block.regs

            cmd = int(hr[HR_COMMAND_WORD])
            setpoint = max(0, min(10000, int(hr[HR_SETPOINT_PCT_X100])))
            ramp_rate = max(10, min(2000, int(hr[HR_RAMP_RATE])))
            deadband = max(5, min(500, int(hr[HR_DEADBAND])))
            fault_reset = int(hr[HR_FAULT_RESET])
            fault_inject = int(hr[HR_FAULT_INJECT])

            actual_pos = int(ir[IR_ACTUAL_POS_X100])
            fsm_state = int(ir[IR_FSM_STATE])
            fault_flags = int(ir[IR_FAULT_FLAGS])
            board_temp = int(ir[IR_BOARD_TEMP_DC])

            # 1. Fault reset handling (rising edge 0 -> 1 or active reset when clear)
            reset_rising = fault_reset == 1 and self._prev_fault_reset == 0
            self._prev_fault_reset = fault_reset
            if reset_rising or (fault_reset == 1 and fault_inject == FAULT_NONE and fsm_state == FSM_FAULT):
                fault_flags = 0
                fault_inject = FAULT_NONE
                hr[HR_FAULT_INJECT] = FAULT_NONE
                self._stuck_elapsed_s = 0.0
                if fsm_state == FSM_FAULT:
                    fsm_state = FSM_IDLE

            # 2. Fault injection handling
            if fault_inject == FAULT_OVERCURRENT:
                fault_flags |= FLAG_OVERCURRENT
                fsm_state = FSM_FAULT
                motor_current = 3250
            elif fault_inject == FAULT_DELAY_MS:
                fault_flags |= FLAG_DELAY_MS
            else:
                fault_flags &= ~FLAG_DELAY_MS

            # 3. Normal state machine (when not latched in FAULT)
            if fsm_state == FSM_FAULT:
                if fault_flags & FLAG_OVERCURRENT:
                    motor_current = 3250
                else:
                    motor_current = 120
            elif cmd == CMD_SAFE_STOP:
                self._stuck_elapsed_s = 0.0
                if actual_pos > 0:
                    actual_pos = max(0, actual_pos - ramp_rate)
                fsm_state = FSM_SAFE_STOP
                motor_current = 35
            elif cmd == CMD_CALIBRATE:
                self._stuck_elapsed_s = 0.0
                self._calibrate_ticks += 1
                if self._calibrate_ticks <= 3:
                    fsm_state = FSM_CALIBRATING
                    motor_current = 420
                else:
                    actual_pos = 0
                    fsm_state = FSM_IDLE
                    hr[HR_COMMAND_WORD] = CMD_IDLE
                    self._calibrate_ticks = 0
                    motor_current = 45
            elif cmd == CMD_MOVE:
                self._calibrate_ticks = 0
                error = setpoint - actual_pos
                if abs(error) <= deadband:
                    self._stuck_elapsed_s = 0.0
                    fsm_state = FSM_HOLDING
                    motor_current = 125
                elif fault_inject == FAULT_STUCK_VALVE:
                    self._stuck_elapsed_s += dt
                    fsm_state = FSM_MOVING
                    motor_current = 1950
                    if self._stuck_elapsed_s >= self.stuck_timeout_s:
                        fault_flags |= FLAG_STUCK_VALVE
                        fsm_state = FSM_FAULT
                        motor_current = 150
                else:
                    self._stuck_elapsed_s = 0.0
                    step = min(abs(error), ramp_rate)
                    actual_pos += step if error > 0 else -step
                    fsm_state = FSM_MOVING
                    motor_current = min(5000, 350 + int(ramp_rate * 0.8))
            else:
                # CMD_IDLE or unknown
                self._stuck_elapsed_s = 0.0
                self._calibrate_ticks = 0
                fsm_state = FSM_IDLE
                motor_current = 45

            # Mild thermal model bounded safely within [150, 950] (15.0..95.0 C)
            target_temp = 280 + int(motor_current / 40)
            if board_temp < target_temp:
                board_temp = min(950, board_temp + 1)
            elif board_temp > target_temp:
                board_temp = max(150, board_temp - 1)

            ir[IR_ACTUAL_POS_X100] = max(0, min(10000, actual_pos))
            ir[IR_MOTOR_CURRENT_MA] = max(0, min(5000, motor_current))
            ir[IR_BOARD_TEMP_DC] = board_temp
            ir[IR_FSM_STATE] = fsm_state
            ir[IR_FAULT_FLAGS] = fault_flags & 0xFFFF

    def set_input_register(self, address: int, value: int) -> None:
        """Directly overwrite an input register (useful for fault/contract tests)."""
        self._ir_block.direct_set(address, value)

    def set_holding_register(self, address: int, value: int) -> None:
        """Directly overwrite a holding register (useful for fault/contract tests)."""
        self._hr_block.direct_set(address, value)

    def snapshot(self) -> dict[str, list[int]]:
        """Return a thread-safe snapshot of holding and input registers."""
        with self._lock:
            return {
                "hr": self._hr_block.direct_get_all(),
                "ir": self._ir_block.direct_get_all(),
            }

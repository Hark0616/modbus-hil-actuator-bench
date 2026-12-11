"""Modbus Hardware-in-the-Loop (HIL) bench for industrial valve actuators."""

from hil_bench.actuator_sim import (
    ActuatorSimulator,
    CMD_CALIBRATE,
    CMD_IDLE,
    CMD_MOVE,
    CMD_SAFE_STOP,
    FAULT_DELAY_MS,
    FAULT_NONE,
    FAULT_OVERCURRENT,
    FAULT_STUCK_VALVE,
    FLAG_DELAY_MS,
    FLAG_OVERCURRENT,
    FLAG_STUCK_VALVE,
    FSM_CALIBRATING,
    FSM_FAULT,
    FSM_HOLDING,
    FSM_IDLE,
    FSM_MOVING,
    FSM_SAFE_STOP,
)
from hil_bench.contract import CheckResult, ContractReport, ContractValidator
from hil_bench.storage import HilStorage

__all__ = [
    "ActuatorSimulator",
    "CheckResult",
    "ContractReport",
    "ContractValidator",
    "HilStorage",
    "CMD_IDLE",
    "CMD_MOVE",
    "CMD_CALIBRATE",
    "CMD_SAFE_STOP",
    "FSM_IDLE",
    "FSM_MOVING",
    "FSM_HOLDING",
    "FSM_CALIBRATING",
    "FSM_FAULT",
    "FSM_SAFE_STOP",
    "FAULT_NONE",
    "FAULT_STUCK_VALVE",
    "FAULT_OVERCURRENT",
    "FAULT_DELAY_MS",
    "FLAG_STUCK_VALVE",
    "FLAG_OVERCURRENT",
    "FLAG_DELAY_MS",
]

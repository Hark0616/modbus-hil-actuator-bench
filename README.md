# Modbus HIL Actuator Bench

[![CI](https://github.com/Hark0616/modbus-hil-actuator-bench/actions/workflows/ci.yml/badge.svg)](https://github.com/Hark0616/modbus-hil-actuator-bench/actions/workflows/ci.yml)

Automated **Hardware-in-the-Loop (HIL)** verification bench and realistic physics/fault simulator for industrial Modbus valve actuators. Designed to validate register contracts, serial/TCP timing tolerances, closed-loop positioning endurance, and fault-latch recovery before commissioning field hardware.

## Architecture

```mermaid
flowchart LR
    CLI["hil_bench.runner (CLI)"] --> Contract["ContractValidator (register_map.json)"]
    CLI --> Interop["Timeout & Retry Sweep"]
    CLI --> Endurance["Endurance Step Cycles (0->100->50->0%)"]
    CLI --> Faults["Fault Injection & Reset Recovery"]

    Contract --> Client["pymodbus Client (TCP or RS-485 RTU)"]
    Interop --> Client
    Endurance --> Client
    Faults --> Client

    Client -->|Modbus TCP| Sim["ActuatorSimulator (Physics + Fault FSM)"]
    Client -->|RS-485 /dev/ttyUSB0| DUT["Physical Valve Actuator DUT"]

    CLI --> SQLite[("SQLite Telemetry DB")]
    CLI --> MD["Markdown Report"]
    CLI --> JUnit["JUnit XML (CI Gate)"]
```

## Features

- **Declarative Register Contract (`config/register_map.json`)**: Validates all Holding Registers (RW) and Input Registers (RO) for bounds, read/write round-trip echo, safe value restoration, and expected firmware ID (`fw_version`).
- **Actuator Physics & Fault Simulator (`ActuatorSimulator`)**: Ephemeral-port Modbus TCP server with closed-loop position slewing (`ramp_rate`, `deadband`), motor current modeling, thermal drift, and deterministic fault injection (`STUCK_VALVE`, `OVERCURRENT`, `DELAY_MS`).
- **Timeout / Retry Interoperability Sweep**: Verifies strict client timeout failure under injected latency (`250 ms`) and recovery with retry-enabled client profiles.
- **Endurance Step Cycling**: Executes repeatable `0% -> 100% -> 50% -> 0%` step trajectories and asserts deadband settling and `HOLDING` state transitions.
- **Telemetry & CI Artifacts**: Persists every check, cycle step, and fault recovery run to SQLite (`runs`, `cycles`, `checks`, `faults` with avg/P95 latency) and exports Markdown + JUnit XML reports.

## Quickstart

### 1. Simulator Mode (Local / CI)

```bash
python -m venv .venv
source .venv/bin/activate        # Windows PowerShell: .venv\Scripts\Activate.ps1
pip install -r requirements.txt

# Run unit + end-to-end test suite
PYTHONPATH=src pytest -v
# Or with standard library unittest:
PYTHONPATH=src python -m unittest discover -s tests -v

# Execute full HIL bench against built-in simulator
PYTHONPATH=src python -m hil_bench.runner \
  --sim \
  --cycles 4 \
  --db reports/demo.db \
  --report reports/demo.md \
  --junit reports/demo.xml
```

### 2. Raspberry Pi RS-485 Hardware Mode (`/dev/ttyUSB0`)

Connect a USB-to-RS485 adapter (e.g., FTDI/CH340) to the valve actuator's RS-485 A/B terminals, verify permissions (`sudo usermod -aG dialout $USER`), and point the runner at the serial device:

```bash
PYTHONPATH=src python -m hil_bench.runner \
  --serial-port /dev/ttyUSB0 \
  --baudrate 19200 \
  --unit-id 1 \
  --cycles 10 \
  --timeout 1.5 \
  --db reports/hw_bench.db \
  --report reports/hw_report.md \
  --junit reports/hw_junit.xml
```

> **Note:** You can also target an external Modbus TCP gateway or PLC directly with `--host <IP> --port 502 --unit-id 1`.

## Register Map (`config/register_map.json`)

### Holding Registers (`0`-based, RW)

| Address | Name | Range | Default | Description |
| ---: | --- | --- | ---: | --- |
| `0` | `command_word` | `0..3` | `0` | `0=IDLE`, `1=MOVE`, `2=CALIBRATE`, `3=SAFE_STOP` |
| `1` | `setpoint_pct_x100` | `0..10000` | `0` | Target opening (`0.00% .. 100.00%`) |
| `2` | `ramp_rate` | `10..2000` | `500` | Position slew rate per physics tick |
| `3` | `deadband` | `5..500` | `50` | Settling deadband tolerance (`% x100`) |
| `4` | `fault_reset` | `0..1` | `0` | Rising-edge fault latch clear (`1=RESET`) |
| `5` | `fault_inject` | `0..3` | `0` | `0=NONE`, `1=STUCK_VALVE`, `2=OVERCURRENT`, `3=DELAY_MS` |

### Input Registers (`0`-based, RO)

| Address | Name | Range | Units / Enum | Description |
| ---: | --- | --- | --- | --- |
| `0` | `actual_pos_x100` | `0..10000` | `% x100` | Measured valve opening |
| `1` | `motor_current_ma` | `0..5000` | `mA` | Motor drive current |
| `2` | `board_temp_dc` | `150..950` | `0.1 °C` | Controller board temperature (`15.0 .. 95.0 °C`) |
| `3` | `fsm_state` | `0..5` | Enum | `0=IDLE`, `1=MOVING`, `2=HOLDING`, `3=CALIBRATING`, `4=FAULT`, `5=SAFE_STOP` |
| `4` | `fault_flags` | `0..65535` | Bitmask | `0x01=STUCK_VALVE`, `0x02=OVERCURRENT`, `0x04=DELAY_MS` |
| `5` | `fw_version` | `100..9999` | Integer | Expected firmware version (`204` = v2.0.4) |

## Sample Report Output

```markdown
# Modbus HIL Actuator Bench Report

- **Target:** `tcp://127.0.0.1:51420 (unit 1)`
- **Status:** **PASSED**

## Summary Metrics

| Metric | Value |
| --- | --- |
| Total Checks | 31 |
| Passed | 31 |
| Failed | 0 |
| Pass Rate | 100.00% |
| Avg Check Latency | 46.812 ms |
| P95 Check Latency | 428.500 ms |
| Endurance Step Transitions | 12 |
| Fault Scenarios | 2 |
```

## License

MIT © 2026 Huber Ivan Fuentes

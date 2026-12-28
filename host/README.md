# Host tools

Python scripts that command the actuator over CAN and log its telemetry.

## Hardware

The laptop talks to the CAN bus through a USB-CAN bridge: an ESP32 running an slcan firmware, wired to an SN65HVD230 CAN transceiver module (120 Ω termination on the module). Any slcan-compatible USB-CAN adapter should also work.

## Setup

```
pip install python-can
```

Set `CHANNEL` at the top of each script to the bridge's COM port (Device Manager → Ports). The bus runs at 1 Mbit/s.

## Scripts

| Script | What it does |
|---|---|
| `velocity_cmd.py` | Runs the speed sequence in `SEQUENCE` (seconds, mode, target in rad/s) and prints every heartbeat |
| `position_cmd.py` | Type an output angle in degrees at the `angle>` prompt; Enter prints the latest heartbeat, `q` quits |
| `torque_cmd.py` | Type a motor current in mA at the `iq mA>` prompt (speed limit `MAX_SPEED`); Enter and `q` work the same way |
| `impedance_cmd.py` | Type a target angle in degrees, stiffness K (N·m/rad) and damping D (N·m·s/rad) at the `angle K D>` prompt, e.g. `0 1 0.05`; Enter and `q` work the same way |

All the scripts send a stop frame when they exit (normally, on Ctrl+C or on an error). If commands stop arriving for 250 ms, the actuator coasts on its own.

The frame layout is in the main [README](../README.md#can-protocol-and-host-tools).

Logs printed by the scripts are not tracked here (`host/*.txt` is ignored); the logs behind the README results are in [`docs/data`](../docs/data).

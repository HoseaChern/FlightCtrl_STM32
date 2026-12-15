# FlightCtrl_STM32

Quadrotor flight-control firmware for the STM32F407VET6. The firmware runs the complete control chain on its own: MPU6050 raw reads, attitude estimation, cascaded PID, X-frame mixing with four PWM outputs, plus watchdog and failsafe handling.

**Project scope**: this repository is the flight controller itself; it can be built, flashed and flown standalone. In flight the sensors come from the MPU6050 and the actuators are the ESCs. In simulation, the `FlightCtrl_Gazebo` repository supplies a Gazebo physical model and raw IMU data; the firmware code is unchanged, and only the sensor source and actuator application point are replaced.

**Project status**: frozen on 2026-12-13. No further feature or documentation expansion; only blocking defects are fixed. Known deviation at freeze: the M4 roll step overshoot is 46.1 %, above the 20 % internal criterion; the M7 600 s HIL run passed.

[中文版本](README.md)

## Roles of the two repositories

| Repository | Responsibility |
| --- | --- |
| `FlightCtrl_STM32` (this one) | Quadrotor flight-control firmware; all control laws and fault handling. |
| `FlightCtrl_Gazebo` | Simulation environment for the no-hardware case; provides only the plant and sensors, and takes no part in control. |

Each repository has its own Git history and can be pushed independently. They are coupled only through 20-byte fixed-length frames on USART6; the protocol is defined in [communication protocol](docs/protocol.md).

For local integration both repositories sit under the same parent directory, i.e. `../FlightCtrl_Gazebo`; this directory relation is used only to run HIL and does not enter documentation prose or build scripts.

## Goals and non-goals

Goals:

1. A 200 Hz attitude control loop on STM32F407 + FreeRTOS.
2. MPU6050 raw six-axis data as the only sensor input, identical in simulation and on hardware.
3. Validate the mixing matrix, thrust model and attitude response with Gazebo Harmonic.
4. Implement watchdog, communication timeout and reboot-count fault handling.

Non-goals:

1. Position control, autonomous missions and obstacle avoidance.
2. Magnetometer heading, absolute yaw hold.
3. RC receiver and ground-station protocol stacks.
4. Mechanical structure and aerodynamic parameter identification.

See the [design document](docs/design.md) for the detailed boundaries.

## Current status

| Stage | Status | Evidence |
| --- | --- | --- |
| CubeMX peripheral skeleton | Done | `FlightCtrl_STM32.ioc`, `Core/` |
| PlatformIO build | Done | `pio run` prints `SUCCESS` |
| Application tasks (M0) | Done | Four tasks and LED heartbeat, see `experiments/logs/m0/uart.log` |
| Communication protocol (M1) | Done | 2000 frames, 0 checksum errors, see [experiments](docs/experiments.md) |
| Attitude estimation (M2) | Done | 600 s at rest: roll/pitch standard deviation 0.163°/0.022°; yaw logged only |
| Basic runtime functions (M3) | Done | Firmware 0.3.3 rework: counters, RTC persistence, button, self-test `0x58`/`0x00`, 5 s summary, `0x04` at 100 ms |
| Control and mixing (M4) | Done with known deviation | Function-pointer FSM, PID, mixing and motor mapping; HIL takeoff, hover, velocity tracking, ground and platform landing pass; roll step overshoot 46.1 % exceeds the 20 % criterion and is kept at freeze |
| Fault handling (M5) | Done | SW2 watchdog stop, reboot count, task liveness, control timeout, communication errors and startup self-test implemented and bench-verified |
| HIL framework (M6) | Done | Framework in the `FlightCtrl_Gazebo` repository; build, world load and bridge self-check pass |
| HIL and freeze (M7) | Done | Pose/velocity interface, velocity tracking, ground and platform takeoff/landing verified; 600 s hover at 0.80-0.82 m, 0.02-0.04 ms latency, no FAILSAFE; results in the `FlightCtrl_Gazebo` repository `docs/experiments.md` |

Stages and acceptance are in the [reproduction document](docs/reproduction.md).

## Feature overview

1. Four tasks: control 5 ms, communication 1 ms, status 50 ms, log 1 s; slow loop 100 ms and 5 s summary are derived by division.
2. Sensing and estimation: raw MPU6050 six-axis reads, complementary roll/pitch filter, gyro-integrated yaw.
3. Control: attitude loop, angular-rate PI(D), velocity/altitude outer loops, X-frame mixing and 200 Hz PWM.
4. State machine: DISARMED, TAKEOFF, HOVER, MANUAL, LAND, FAILSAFE, plus FORWARD, BACKWARD, TURN_LEFT_FORWARD and TURN_RIGHT_FORWARD direction states used for debugging and verification only. MANUAL is the actual control core and the only state that reads the `dir_north`, `dir_east`, `speed_cms`, `dir_up` and `speed_v_cms` velocity fields; setpoint timeout is 100 ms.
5. Basic runtime: 0-9999 counters, RTC time and reboot count, three keys, LED heartbeat, USART1 timestamped log.
6. Protocol: USART6 20-byte frames with a five-state receive parser dispatched through a function-pointer table; 0x03 command, 0x01/0x05/0x06 sensor truth, 0x02 telemetry and 0x04 status.

## Quick check

From the workspace root:

```bash
pio run
```

The last line is expected to contain `SUCCESS`. Full build, flash and bench-test steps are in the [reproduction document](docs/reproduction.md).

## Tooling

| Tool | Purpose | Usage or caller |
| --- | --- | --- |
| `tools/serial_ports.py` | Resolve USART1/6 adapters by VID:PID | `python3 tools/serial_ports.py hil`; reproduction and Gazebo launch |
| `tools/serial_capture.py` | Capture filtered USART1 ASCII logs | `--port/--baud/--seconds/--out`; M2/M3/M7 steps |
| `tools/protocol_check.py` | Inject 0x03 and measure 0x02/0x04 loss, intervals and checksums | M1/M3/M5 acceptance |
| `tools/control_analysis.py` | Pole-zero, root-locus, Bode and step metrics | See [control analysis](docs/control_analysis.md) |
| `tests/host/test_m4.c` | Host-side mixer, PID and FSM tests | Section 5 of `docs/reproduction.md` |
| `add_fpu_link_flags.py` | Add hard-float link flags | `extra_scripts` in `platformio.ini` |

## Repository map

```text
FlightCtrl_STM32/
├── Core/
│   ├── Inc/                 # CubeMX-generated headers
│   └── Src/                 # CubeMX-generated sources, main.c, freertos.c
├── Drivers/                 # STM32F4 HAL and CMSIS, CubeMX export backup
├── Middlewares/             # FreeRTOS sources
├── docs/                    # Hardware, design, protocol, architecture, reproduction, experiments, troubleshooting, references
├── experiments/logs/        # Read-only experiment archive
├── tools/                   # Serial capture, protocol checks, port discovery and control analysis
├── FlightCtrl_STM32.ioc     # CubeMX project configuration
├── platformio.ini           # PlatformIO build entry
├── add_fpu_link_flags.py    # Hard-float link flags
└── Makefile                 # CubeMX export, not the build entry
```

## Documentation index

| Document | Question it answers |
| --- | --- |
| [docs/index.md](docs/index.md) | Reading order and documentation conventions |
| [docs/hardware.md](docs/hardware.md) | Board power, pinout, connectors and hardware conflicts |
| [docs/design.md](docs/design.md) | Model, equations, mixing, estimation, control and risks |
| [docs/control_analysis.md](docs/control_analysis.md) | Loop transfer functions, complex-plane criteria, performance metrics and tuning usage |
| [docs/protocol.md](docs/protocol.md) | Frame format, message types, state machine and simulation contract |
| [docs/architecture.md](docs/architecture.md) | Tasks, budgets, fault handling and build boundaries |
| [docs/reproduction.md](docs/reproduction.md) | Commands, stages and acceptance |
| [docs/experiments.md](docs/experiments.md) | Measured values, predicted values and deviations |
| [docs/report/report.tex](docs/report/report.tex) | Technical report covering both repositories (XeLaTeX) |
| [docs/troubleshooting.md](docs/troubleshooting.md) | Symptoms and diagnosis |
| [docs/references.md](docs/references.md) | Primary sources and access dates |

All documents except this README are written in Chinese. The architecture and commands of the simulation environment are in the `FlightCtrl_Gazebo` repository `docs/`.

## License

Apache License 2.0, see [LICENSE](LICENSE).

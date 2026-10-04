# ADAS Pipeline Simulator

Python simulation of an advanced driver-assistance (ADAS) pipeline: a LIDAR sensor, signal processing, an ECU decision layer, a microcontroller with scheduler and watchdog, and brake/throttle actuators talking over a simulated CAN bus.

| | |
|---|---|
| **Author** | Tiago Rodrigues · Universidade Tecnológica Federal do Paraná (UTFPR) |
| **Date** | 2026-08-17 |
| **Context** | Personal portfolio project |
| **Stack** | Python · matplotlib |

> **Resumo (PT).** Simulação em Python da arquitetura de um sistema ADAS: sensor LIDAR, filtro de sinal, ECU com máquina de estados, microcontrolador com escalonador e watchdog, e atuadores de freio e acelerador comunicando por um barramento CAN simulado, com padrões de projeto GoF.

## Design patterns

| Pattern | Where |
|---|---|
| Factory Method | `SensorFactory` creates concrete sensors |
| Observer | `CANBus` publishes frames to subscribed ECUs and loggers |
| Strategy | `ControlStrategy` family: adaptive cruise control vs. emergency braking |
| State | `ECUState` family: INIT, IDLE, ACTIVE, SAFE, FAULT |
| Singleton | `Microcontroller`: one runtime per ECU node |
| Command | `ActuatorCommand` decouples ECU decisions from actuator calls |
| Mediator (light) | `CANBus` mediates communication between components |

## Automotive concepts modelled

- **CAN bus** frames with ID, DLC, payload and timestamp.
- **Fixed-rate task scheduler** on the microcontroller, as in an OSEK/AUTOSAR OS (sensor task at 100 Hz, control task at 50 Hz).
- **Software watchdog** that moves the ECU to FAULT when a task overruns.
- **Diagnostic trouble codes (DTC)** logged by a `DiagnosticManager`, with safe and limp-home states.

## How it works

1. `LidarSensor` measures the distance to an obstacle and publishes raw readings on the CAN bus.
2. A `MovingAverageFilter` smooths the readings.
3. The ECU applies its state machine and a control strategy (ACC or emergency braking).
4. Its decisions go back on the CAN bus as actuator commands.
5. The `Microcontroller` schedules the tasks and runs the watchdog; `BrakeActuator` and `ThrottleActuator` apply the commands.

## Output

The plot shows the obstacle distance with the emergency-braking threshold (top), throttle and brake positions from 0 to 1 (middle) and the ECU state over time (bottom). In the run shown, 995 CAN frames were exchanged and no DTC was logged.

<img width="1089" height="889" alt="ADAS pipeline simulation: distance, actuators and ECU state over time" src="https://github.com/user-attachments/assets/e87587db-80b9-4041-8038-deb23339ceae" />

## How to run

```bash
pip install matplotlib
python adas_pipeline_simulator.py
```

It also runs in Google Colab: paste the script into a cell and run it.

"""
AUTOMOTIVE ADAS PIPELINE SIMULATION
====================================
LIDAR Sensor -> Signal Processing -> ECU (Decision Layer) -> Microcontroller
(Scheduler/Watchdog) -> Actuators (Brake / Throttle)
 
Goal: portfolio piece that mirrors real automotive software engineering
concepts (loosely inspired by AUTOSAR layering) while showcasing classic
GoF design patterns in a realistic, testable Python/OOP codebase.
 
DESIGN PATTERNS USED
---------------------
1. Factory Method   -> SensorFactory creates concrete sensors
2. Observer          -> CANBus publishes messages to subscribed ECUs/loggers
3. Strategy          -> ControlStrategy family (ACC vs Emergency Brake logic)
4. State             -> ECUState family (INIT / IDLE / ACTIVE / SAFE / FAULT)
5. Singleton         -> Microcontroller (one MCU runtime instance per ECU node)
6. Command           -> ActuatorCommand family decouples ECU decisions from
                         the actual actuator hardware call
7. Mediator (light)  -> CANBus also mediates cross-component communication,
                         which is how real ECUs talk to each other
 
AUTOMOTIVE CONCEPTS MODELLED
------------------------------
- CAN bus frames (ID, DLC, payload, timestamp) as the real inter-ECU medium
- A fixed-rate task scheduler on the microcontroller (like an OSEK/AUTOSAR
  OS running periodic tasks: 100 Hz sensor task, 50 Hz control task)
- A software watchdog that trips a FAULT state if a task overruns
- Diagnostic Trouble Codes (DTC) logged by a DiagnosticManager, similar to
  how a real ECU would set a DTC and go to a "limp home" / safe state
- ASIL-style comment tags on safety-relevant logic paths
 
Run top to bottom in Google Colab. Only dependency is matplotlib (preinstalled).
"""


import random
import time
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import List, Optional, Dict
from collections import deque
import matplotlib.pyplot  as plt

# [CELL 2] -----------------------------------------------------------------
# ---------------------------------------------------------------------------
# CAN BUS LAYER  (Observer / Mediator pattern)
# ---------------------------------------------------------------------------
# In a real vehicle, ECUs never call each other's methods directly - they
# publish/subscribe via a shared bus (CAN, CAN-FD, or an internal SOME/IP
# service in newer platforms). We model that decoupling here.

@dataclass
class CANMessage:
  can_id: int
  dlc: int
  data: Dict[str, float]
  timestamp: float = field(default_factory=time.time)

  def __repr__(self):
    return f"CAN[0x{self.can_id:03}] DLC={self.dlc} data={self.data}"

class CANSubscriber(ABC):

    @abstractmethod
    def on_can_message(self, msg: 'CANMessage') -> None:
      pass # Adicionado para resolver o IndentationError

class CANBus:
  def __init__(self):
      self.subscribers: List['CANSubscriber'] = [] # Corrigido o nome da variável de 'subscribe' para 'subscribers' e adicionada referência futura
      self.traffic_log: List[CANMessage] = []

  def subscribe(self, node: 'CANSubscriber') -> None: # Corrigido o nome do parâmetro de 'none' para 'node' e adicionada referência futura
      self.subscribers.append(node)

  def publish(self, msg: CANMessage) -> None:
      self.traffic_log.append(msg)
      for sub in self.subscribers: # Corrigido o nome da variável de '_subscribers' para 'subscribers'
        sub.on_can_message(msg)

CAN_ID_LIDAR_RAW =0x100
CAN_ID_LIDAR_FILTERED = 0x101
CAN_ID_ACTUATOR_CMD = 0x200
CAN_ID_DTC = 0x7DF

class Sensor(ABC):
  def __init__(self, name: str, bus: CANBus):
    self.name = name
    self.bus = bus

  @abstractmethod
  def read(self, t:float) -> float:
    pass # Adicionado para resolver o IndentationError

  def publish_raw(self, value: float) -> None:
    self.bus.publish(CANMessage(CAN_ID_LIDAR_RAW, 4, {"distance_m": value}))

class LidarSensor(Sensor):
  def __init__(self, bus: CANBus, initial_distance_m: float = 80.0,
               approach_speed_mps:float = 4.0, noise_std_m:float = 0.15,
               dropout_prob: float = 0.02):
    super().__init__("LIDAR_FRONT",bus)
    self.true_distance = initial_distance_m
    self.approach_speed = approach_speed_mps
    self.noise_std = noise_std_m # Corrigido o typo 'noite_std'
    self.dropout_prob = dropout_prob

  def read(self, t:float) ->Optional[float]:
    self.true_distance = max(0.0, self.true_distance - self.approach_speed * 0.02)

    if random.random() < self.dropout_prob:
      return None

    noisy = self.true_distance + random.gauss(0, self.noise_std)
    self.publish_raw(noisy)
    return noisy

class SensorFactory: # Adicionado ':'

  @staticmethod
  def create(sensor_type: str, bus:CANBus, **kwargs) -> Sensor:
    registry = {
        "lidar":LidarSensor,
    }
    if sensor_type not in registry:
       raise ValueError(f"Unknown sensor type: {sensor_type}")
    return registry[sensor_type](bus,**kwargs)

class MovingAverageFilter:
  def __init__(self, window:int= 5):
    self.window = window
    self._buffer:deque = deque(maxlen=window)
    self._last_valid: Optional[float] = None

  def update(self, value: Optional[float]) -> Optional[float]:
    if value is None:
      return self._last_valid
    self._buffer.append(value)
    filtered = sum(self._buffer) / len(self._buffer)
    self._last_valid = filtered
    return filtered

class DiagnosticManager(CANSubscriber):

  def __init__(self):
    self.dtc_log: List[str] = []

  def on_can_message(self, msg:CANMessage) -> None:
    if msg.can_id == CAN_ID_DTC:
      self.dtc_log.append(f"[{msg.timestamp:.2f}] {msg.data.get('code')}")

  def raise_dtc(self, bus: CANBus, code: str) -> None:
    bus.publish(CANMessage(CAN_ID_DTC, 2, {"code":code}))


@dataclass
class ControlOutput:
  throttle: float
  brake: float
  reason: str

class ControlStrategy(ABC):

  @abstractmethod
  def decide(self, distance_m: Optional[float], ego_speed_mps:float)->ControlOutput:
    pass
    
class AdaptiveCruiseControlStrategy(ControlStrategy):
    
  def __init__(self, target_gap_m: float = 25.0):
    self.target_gap_m = target_gap_m

  def decide(self, distance_m, ego_speed_mps) -> ControlOutput:
    if distance_m is None:
      return ControlOutput(throttle =0.0, brake = 0.0, reason="ACC: no signal,coasting")

    gap_error = distance_m - self.target_gap_m
    if gap_error > 0:
      throttle = min(0.6, gap_error / 30.0)
      return ControlOutput(throttle=throttle, brake=0.0, reason="ACC: closing gap")

    else:
      brake = min(0.5, abs(gap_error) / 20.0)
      return ControlOutput(throttle =0.0, brake=brake, reason="ACC: opening gap/slowing")


class EmergencyBrakeStrategy(ControlStrategy):

  CRITICAL_DISTANCE_M = 8.0

  def decide(self, distance_m, ego_speed_mps) -> ControlOutput:
    return ControlOutput(throttle=0.0, brake=1.0, reason="AEB: collision imminent")


# ---------------------------------------------------------------------------
# ECU STATE MACHINE  (State pattern)
# ---------------------------------------------------------------------------
 
class ECUState(ABC):
    """Base state. Real ECUs run a startup/BIST sequence before going
    operational, and always have a defined safe state for faults."""
 
    @abstractmethod
    def handle(self, ecu: "ECU", distance_m: Optional[float]) -> None:
        ...
 
    @property
    def name(self) -> str:
        return self.__class__.__name__
 
 
class InitState(ECUState):
    """Power-on self test (BIST). Transitions to Idle once 'boot' is done."""
 
    def handle(self, ecu: "ECU", distance_m):
        ecu.boot_cycles += 1
        if ecu.boot_cycles >= 3:
            ecu.set_state(IdleState())
 
 
class IdleState(ECUState):
    """Waiting for a valid sensor stream before engaging control."""
 
    def handle(self, ecu: "ECU", distance_m):
        if distance_m is not None:
            ecu.set_state(ActiveState())
 
 
class ActiveState(ECUState):
    """Normal closed-loop control: strategy picked dynamically per cycle."""
 
    def handle(self, ecu: "ECU", distance_m):
        if distance_m is not None and distance_m < EmergencyBrakeStrategy.CRITICAL_DISTANCE_M:
            ecu.strategy = ecu.emergency_strategy
        else:
            ecu.strategy = ecu.acc_strategy
 
        output = ecu.strategy.decide(distance_m, ecu.ego_speed_mps)
        ecu.last_output = output
 
        if isinstance(ecu.strategy, EmergencyBrakeStrategy):
            ecu.set_state(SafeState())
 
 
class SafeState(ECUState):
    """
    Fail-operational / fail-safe hold state after an AEB event or fault.
    Real systems require an explicit reset/re-arm condition to leave this
    state, not an automatic bounce-back - that's a safety requirement.
    """
 
    def __init__(self):
        self.cycles_in_state = 0
 
    def handle(self, ecu: "ECU", distance_m):
        self.cycles_in_state += 1
        ecu.last_output = ControlOutput(throttle=0.0, brake=1.0, reason="SAFE STATE: holding")
        if self.cycles_in_state > 15 and distance_m is not None and distance_m > 15.0:
            ecu.set_state(IdleState())  # simple re-arm condition for the demo
 
 
class FaultState(ECUState):
    """Entered if the microcontroller watchdog trips (task overrun)."""
 
    def handle(self, ecu: "ECU", distance_m):
        ecu.last_output = ControlOutput(throttle=0.0, brake=1.0, reason="FAULT: MCU watchdog")

# ---------------------------------------------------------------------------
# ECU  (context for State + Strategy patterns, also a CAN subscriber)
# ---------------------------------------------------------------------------
 
class ECU(CANSubscriber):
    """
    The 'brain'. Subscribes to raw LIDAR frames on the bus, filters them,
    runs the state machine (which picks and executes a control strategy),
    and publishes an actuator command frame back onto the bus.
    """
 
    def __init__(self, bus: CANBus, diagnostics: DiagnosticManager):
        self.bus = bus
        self.diagnostics = diagnostics
        self.filter = MovingAverageFilter(window=5)
        self.acc_strategy = AdaptiveCruiseControlStrategy()
        self.emergency_strategy = EmergencyBrakeStrategy()
        self.strategy: ControlStrategy = self.acc_strategy
 
        self._state: ECUState = InitState()
        self.boot_cycles = 0
        self.ego_speed_mps = 15.0  # constant for simplicity in this demo
        self.last_output = ControlOutput(0.0, 0.0, "boot")
        self._latest_raw_distance: Optional[float] = None
 
        bus.subscribe(self)
 
    def set_state(self, new_state: ECUState) -> None:
        if isinstance(new_state, SafeState):
            self.diagnostics.raise_dtc(self.bus, "P0AEB - Emergency Brake Engaged")
        self._state = new_state
 
    def on_can_message(self, msg: CANMessage) -> None:
        if msg.can_id == CAN_ID_LIDAR_RAW:
            self._latest_raw_distance = msg.data["distance_m"]
 
    def force_fault(self) -> None:
        self.diagnostics.raise_dtc(self.bus, "U0100 - MCU Watchdog Timeout")
        self.set_state(FaultState())
 
    def step(self) -> ControlOutput:
        filtered_distance = self.filter.update(self._latest_raw_distance)
        if filtered_distance is not None:
            self.bus.publish(CANMessage(CAN_ID_LIDAR_FILTERED, 4,
                                         {"distance_m": filtered_distance}))
        self._state.handle(self, filtered_distance)
        self.bus.publish(CANMessage(CAN_ID_ACTUATOR_CMD, 8, {
            "throttle": self.last_output.throttle,
            "brake": self.last_output.brake,
        }))
        return self.last_output

#------------------------------
# ACTUATOR LAYER  (Command pattern)
# ---------------------------------------------------------------------------
 
class ActuatorCommand(ABC):
    @abstractmethod
    def execute(self) -> None:
        ...
 
 
class Actuator(ABC):
    def __init__(self, name: str):
        self.name = name
        self.position = 0.0  # 0..1
 
    @abstractmethod
    def apply(self, value: float) -> None:
        ...
 
 
class BrakeActuator(Actuator):
    def apply(self, value: float) -> None:
        self.position = max(0.0, min(1.0, value))
 
 
class ThrottleActuator(Actuator):
    def apply(self, value: float) -> None:
        self.position = max(0.0, min(1.0, value))
 
 
class BrakeCommand(ActuatorCommand):
    def __init__(self, actuator: BrakeActuator, value: float):
        self.actuator = actuator
        self.value = value
 
    def execute(self) -> None:
        self.actuator.apply(self.value)
 
 
class ThrottleCommand(ActuatorCommand):
    def __init__(self, actuator: ThrottleActuator, value: float):
        self.actuator = actuator
        self.value = value
 
    def execute(self) -> None:
        self.actuator.apply(self.value)

#---------------------------------------------------------------------------
# MICROCONTROLLER  (Singleton + periodic task scheduler + watchdog)
# ---------------------------------------------------------------------------
 
class Microcontroller:
    """
    Represents the MCU that hosts the ECU software. Only one runtime per
    node - modeled as a Singleton. Runs a simple rate-based scheduler,
    similar in spirit to an AUTOSAR OS / OSEK task table, and a software
    watchdog that must be 'kicked' every cycle or the node goes FAULT.
    """
 
    _instance: Optional["Microcontroller"] = None
 
    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance
 
    def __init__(self, ecu: ECU, sensor: LidarSensor, bus: CANBus,
                 sensor_rate_hz: int = 100, control_rate_hz: int = 50,
                 watchdog_timeout_cycles: int = 5):
        if getattr(self, "_initialized", False):
            return  # Singleton guard: don't re-init on repeated construction
        self.ecu = ecu
        self.sensor = sensor
        self.bus = bus
        self.sensor_period = max(1, 100 // sensor_rate_hz)
        self.control_period = max(1, 100 // control_rate_hz)
        self.watchdog_timeout = watchdog_timeout_cycles
        self._missed_kicks = 0
        self._cycle = 0
        self._initialized = True
 
    def _watchdog_kick(self, ok: bool) -> None:
        if ok:
            self._missed_kicks = 0
        else:
            self._missed_kicks += 1
            if self._missed_kicks >= self.watchdog_timeout:
                self.ecu.force_fault()
 
    def run_cycle(self, t: float) -> Optional[ControlOutput]:
        """One scheduler tick (base rate). Dispatches sensor/control tasks
        according to their configured periods, like a real OS tick handler."""
        self._cycle += 1
        output = None
 
        sensor_due = self._cycle % self.sensor_period == 0
        control_due = self._cycle % self.control_period == 0
 
        try:
            if sensor_due:
                self.sensor.read(t)  # publishes CAN_ID_LIDAR_RAW internally
            if control_due:
                output = self.ecu.step()
            self._watchdog_kick(ok=True)
        except Exception:
            self._watchdog_kick(ok=False)
 
        return output
 

# ---------------------------------------------------------------------------
# SIMULATION HARNESS
# ---------------------------------------------------------------------------
 
def run_simulation(num_cycles: int = 400):
    bus = CANBus()
    diagnostics = DiagnosticManager()
    bus.subscribe(diagnostics)
 
    lidar = SensorFactory.create(
        "lidar", bus,
        initial_distance_m=80.0, approach_speed_mps=4.0,
        noise_std_m=0.15, dropout_prob=0.03,
    )
    ecu = ECU(bus, diagnostics)
    mcu = Microcontroller(ecu, lidar, bus, sensor_rate_hz=100, control_rate_hz=50)
 
    brake_actuator = BrakeActuator("FRONT_BRAKE")
    throttle_actuator = ThrottleActuator("THROTTLE_BODY")
 
    history = {"t": [], "distance": [], "throttle": [], "brake": [], "state": []}
 
    for i in range(num_cycles):
        t = i * 0.02  # 100 Hz base tick -> 20 ms per cycle
        output = mcu.run_cycle(t)
 
        if output is not None:
            BrakeCommand(brake_actuator, output.brake).execute()
            ThrottleCommand(throttle_actuator, output.throttle).execute()
 
        history["t"].append(t)
        history["distance"].append(lidar.true_distance)
        history["throttle"].append(throttle_actuator.position)
        history["brake"].append(brake_actuator.position)
        history["state"].append(ecu._state.name)
 
    return history, diagnostics, bus

# ---------------------------------------------------------------------------
# RUN + PLOT
# ---------------------------------------------------------------------------
 
history, diagnostics, bus = run_simulation(num_cycles=500)
 
fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
 
axes[0].plot(history["t"], history["distance"], color="tab:blue")
axes[0].axhline(EmergencyBrakeStrategy.CRITICAL_DISTANCE_M, color="red",
                 linestyle="--", label="AEB critical distance")
axes[0].set_ylabel("Distance to obstacle (m)")
axes[0].legend(loc="upper right")
axes[0].set_title("LIDAR -> ECU -> MCU -> Actuator pipeline simulation")
 
axes[1].plot(history["t"], history["throttle"], color="tab:green", label="Throttle")
axes[1].plot(history["t"], history["brake"], color="tab:red", label="Brake")
axes[1].set_ylabel("Actuator position (0-1)")
axes[1].legend(loc="upper right")
 
# Encode ECU state as a numeric track for a simple step-plot
state_order = ["InitState", "IdleState", "ActiveState", "SafeState", "FaultState"]
state_idx = [state_order.index(s) for s in history["state"]]
axes[2].step(history["t"], state_idx, where="post", color="tab:purple")
axes[2].set_yticks(range(len(state_order)))
axes[2].set_yticklabels(state_order)
axes[2].set_ylabel("ECU state")
axes[2].set_xlabel("Time (s)")
 
plt.tight_layout()
plt.show()
 
print(f"\nCAN bus traffic captured: {len(bus.traffic_log)} frames")
print(f"DTCs logged: {len(diagnostics.dtc_log)}")
for entry in diagnostics.dtc_log:
    print("  ", entry)
 

"""EV4 low-speed steering shudder mitigation that preserves full LKAS angle authority.

Two independent pieces, both driven at DT_CTRL (100 Hz):

AngleStepSmoother
  card publishes carOutput on every CAN tick, while carControl can arrive with
  jitter, causing the 0x0CB angle to repeat 1-4 ticks and jump. During fast
  low-speed turns this staircase excites the EV4 steering column's 9-10 Hz mode.
  A short 15-18 ms first-order filter below 50 km/h removes most of it.

ShudderDamper
  Full angle torque (250) can still self-excite the MDPS angle loop at 9-10 Hz
  after a road bump even on a steady command. Watches column torque for a
  sustained 6-16 Hz alternating oscillation and only then briefly drops the
  torque ceiling (150-190), ramping straight back to full authority once gone.
"""
from collections import deque
import math

from opendbc.car import DT_CTRL

# --- low-speed 0x0CB step smoothing ---
SMOOTH_SPEED_BP = (0.0, 11.1, 13.9)  # m/s (0, 40, 50 km/h)
SMOOTH_TAU_V = (0.018, 0.015, 0.0)

# --- shudder detection on STEERING_COL_TORQUE ---
HP_TAU = 0.03            # s, high-pass corner ~5.3 Hz removes driver/slow torque
ENERGY_TAU = 0.10        # s, band-energy smoothing
FLIP_DEADBAND = 22.0     # torque units, rejects normal loaded-corner road noise (+/-12..18)
FLIP_WINDOW = int(0.4 / DT_CTRL)
FLIP_MIN_INTERVAL = 3    # ticks (<=16.7 Hz)
FLIP_MAX_INTERVAL = 8    # ticks (>=6.25 Hz)
FLIP_MIN_COUNT = 6       # 3 full alternating cycles inside 0.4 s (real 10 Hz hits 7-8)
RMS_ENTER = 42.0         # normal EV4 corner/highway road noise 20-40, true 10 Hz shudder 47-75+
RMS_HOLD = 30.0          # release promptly once ringing subsides (prevents 30 s corner latch)

# --- damping action ---
DAMP_HOLD = int(0.20 / DT_CTRL)
DAMP_SPEED_BP = (8.3, 13.9, 16.7)    # m/s (30, 50, 60 km/h): low-speed only, full 250 >= 60 km/h
DAMP_TORQUE_V = (175.0, 225.0, 250.0)
DAMP_RATE_DOWN = 6.0                 # per tick, smooth ~0.12 s down to 175
DAMP_RATE_UP = 6.0                   # per tick, smooth ~0.12 s back to 250


def _scalar_interp(x: float, xp: tuple[float, ...], fp: tuple[float, ...]) -> float:
  if x <= xp[0]:
    return float(fp[0])
  for i in range(1, len(xp)):
    if x <= xp[i]:
      x0, x1 = xp[i - 1], xp[i]
      return float(fp[i - 1] + (fp[i] - fp[i - 1]) * (x - x0) / (x1 - x0))
  return float(fp[-1])


class AngleStepSmoother:
  def __init__(self) -> None:
    self.value: float | None = None

  def reset(self) -> None:
    self.value = None

  def update(self, target: float, v_ego: float, active: bool) -> float:
    tgt = float(target)
    if not math.isfinite(tgt):
      return 0.0
    v = float(v_ego) if math.isfinite(float(v_ego)) else 0.0
    tau = _scalar_interp(v, SMOOTH_SPEED_BP, SMOOTH_TAU_V)
    if not active or self.value is None or tau <= 0.0:
      self.value = tgt
      return tgt
    self.value += DT_CTRL / (tau + DT_CTRL) * (tgt - self.value)
    return self.value


class ShudderDamper:
  def __init__(self, full_torque: float) -> None:
    self.full_torque = float(full_torque)
    self.lp: float | None = None
    self.energy: float = 0.0
    self.flip_sign: int = 0
    self.last_flip: int | None = None
    self.flips: deque[int] = deque()
    self.frame: int = 0
    self.hold: int = 0
    self.cap: float = self.full_torque
    self.active: bool = False

  def reset(self) -> None:
    self.lp = None
    self.energy = 0.0
    self.flip_sign = 0
    self.last_flip = None
    self.flips.clear()
    self.frame = 0
    self.hold = 0
    self.cap = self.full_torque
    self.active = False

  @property
  def rms(self) -> float:
    return math.sqrt(self.energy)

  def _detect(self, torque: float) -> bool:
    if self.lp is None:
      self.lp = torque
    self.lp += DT_CTRL / (HP_TAU + DT_CTRL) * (torque - self.lp)
    hp = torque - self.lp
    self.energy += DT_CTRL / (ENERGY_TAU + DT_CTRL) * (hp * hp - self.energy)

    sign = 1 if hp > FLIP_DEADBAND else (-1 if hp < -FLIP_DEADBAND else 0)
    if sign != 0 and sign != self.flip_sign:
      if self.flip_sign != 0 and self.last_flip is not None:
        interval = self.frame - self.last_flip
        if FLIP_MIN_INTERVAL <= interval <= FLIP_MAX_INTERVAL:
          self.flips.append(self.frame)
      self.flip_sign = sign
      self.last_flip = self.frame
    while self.flips and self.frame - self.flips[0] > FLIP_WINDOW:
      self.flips.popleft()

    oscillating = len(self.flips) >= FLIP_MIN_COUNT
    threshold = RMS_HOLD if self.hold > 0 else RMS_ENTER
    return oscillating and self.rms >= threshold

  def update(self, column_torque: float, v_ego: float, active: bool) -> float:
    self.frame += 1
    if not active:
      self.reset()
      return self.full_torque

    tq = float(column_torque) if math.isfinite(float(column_torque)) else 0.0
    v = float(v_ego) if math.isfinite(float(v_ego)) else 0.0

    if v >= DAMP_SPEED_BP[-1]:
      self.hold = 0
      self.active = False
      self.flips.clear()
      self.cap = min(self.full_torque, self.cap + DAMP_RATE_UP)
      return self.cap

    if self._detect(tq):
      self.hold = DAMP_HOLD
    elif self.hold > 0:
      self.hold -= 1

    self.active = self.hold > 0
    target = min(self.full_torque, _scalar_interp(v, DAMP_SPEED_BP, DAMP_TORQUE_V)) if self.active else self.full_torque
    if target < self.cap:
      self.cap = max(target, self.cap - DAMP_RATE_DOWN)
    else:
      self.cap = min(target, self.cap + DAMP_RATE_UP)
    return self.cap

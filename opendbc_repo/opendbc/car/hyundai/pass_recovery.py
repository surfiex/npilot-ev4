"""EV4: attenuate residual steering into an aborted automatic lane change.

Ported from ssikssik-pilot (3a18125d4) and adapted for nPilot EV4 ATC/auto-overtake:
- Arms during `laneChangeStarting` when the lane change originated from automatic overtake/ATC.
- If the lane change aborts to `off` within 150 ms of `laneChangeStarting`, suppresses residual
  steering requests into the cancelled side for 1.0 s, then fades linearly back over 1.0 s.
- Never commands an opposite-side correction, and if the driver counter-steers against the
  cancelled direction, caps steering authority to `25 + 225 * blend` so the driver always wins.
"""
from __future__ import annotations


class PassRecovery:
  def __init__(self) -> None:
    self.armed: int = 0
    self.side: int = 0
    self.last_seen: int = 0
    self.since: int = 0
    self.override: bool = False

  def update(self, now: int, active: bool, meta, cs, target: float, *, auto_side: str = "") -> tuple[float, float]:
    if not active or now < self.last_seen or now < self.since:
      self.__init__()
      return target, 250.0
    phase = str(getattr(meta, "laneChangeState", ""))
    if phase == "laneChangeStarting":
      direction = str(getattr(meta, "laneChangeDirection", ""))
      origin = str(getattr(meta, "autoOvertakeDirection", "") or auto_side or "")
      self.armed = {"left": 1, "right": -1}.get(direction, 0) if origin == direction else 0
      self.last_seen = now
    elif phase == "off" and self.armed:
      if now - self.last_seen <= 150_000_000:
        self.side, self.since, self.override = self.armed, now, False
      self.armed = 0
    elif phase in ("laneChangeFinishing", "preLaneChange"):
      self.armed = 0

    if not self.side or now - self.since >= 2_000_000_000:
      self.side = 0
      return target, 250.0
    if bool(getattr(cs, "steeringPressed", False)) and self.side * float(getattr(cs, "steeringTorque", 0.0)) < 0.0:
      self.since, self.override = now, True

    # No steering into the cancelled side for one second, then fade back over one second.
    # Never request a correction in the opposite direction or increase handover authority.
    blend = max(0.0, (now - self.since) * 1e-9 - 1.0)
    cur_angle = float(getattr(cs, "steeringAngleDeg", 0.0))
    if self.side * (target - cur_angle) > 0.0:
      target = cur_angle + blend * (target - cur_angle)
    return target, (25.0 + 225.0 * blend) if self.override else 250.0

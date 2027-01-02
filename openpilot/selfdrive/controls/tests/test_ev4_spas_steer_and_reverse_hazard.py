from pathlib import Path
from types import SimpleNamespace
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, spas
from opendbc.car.hyundai.carcontroller import (
  EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES,
  EV4_REVERSE_HAZARD_OFF_TAIL_FRAMES,
  Ev4ReverseHazardController,
  Ev4SpasSteerAssist,
  SPAS_ASSIST_ASK_FRAMES,
  SPAS_ASSIST_ECHO_WAIT_FRAMES,
  SPAS_ASSIST_OVERRIDE_FRAMES,
  SPAS_ASSIST_RATE_DEG_PER_TICK,
  SPAS_ASSIST_REJECT_COOLDOWN_FRAMES,
)
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.selfdrive.controls.ntune import GroupType, NTUNE_SCHEMA, ntune_defaults


def _make_ev4_cp(*, with_blinker_kick: bool = True):
  safety_param = HyundaiSafetyFlags.CAMERA_SCC.value | HyundaiSafetyFlags.LONG.value
  if with_blinker_kick:
    safety_param |= HyundaiSafetyFlags.CANFD_BLINKER_KICK.value
  return SimpleNamespace(
    carFingerprint=CAR.KIA_EV4,
    flags=int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.ANGLE_CONTROL),
    openpilotLongitudinalControl=True,
    pcmCruise=True,
    safetyConfigs=[SimpleNamespace(safetyParam=safety_param)],
  )


def _make_ready_monitor(now: float = 100.0) -> spas.StockMonitor:
  mon = spas.StockMonitor(bus=0)
  for i in range(12):
    t = now - (11 - i) * 0.02
    mon.observe(0x165, 0, spas.frame(0x165, i, None, 0).dat, t)
    mon.observe(0x16A, 0, spas.frame(0x16A, i, None, 0).dat, t)
  return mon


def _refresh_monitor(mon: spas.StockMonitor, now: float) -> None:
  c165 = mon.next_counter(0x165)
  c16a = mon.next_counter(0x16A)
  mon.observe(0x165, 0, spas.frame(0x165, c165, None, 0).dat, now)
  mon.observe(0x16A, 0, spas.frame(0x16A, c16a, None, 0).dat, now)


def _make_mdps_raw(pa_mode: int = 3) -> bytes:
  b = bytearray(24)
  b[5] = 0x40 | (pa_mode & 0x07)
  return bytes(b)


def _make_cs(
  *,
  v_kph: float = 15.0,
  angle_deg: float = 155.0,
  gear=structs.CarState.GearShifter.drive,
  can_valid: bool = True,
  gas_pressed: bool = False,
  steering_pressed: bool = False,
  pa_mode: int = 3,
  monitor: spas.StockMonitor | None = None,
):
  v_ms = v_kph * CV.KPH_TO_MS
  return SimpleNamespace(
    spas_monitor=monitor,
    mdps_raw=_make_mdps_raw(pa_mode),
    is_metric=True,
    ccnc_0x161=None,
    ccnc_0x161_raw=None,
    ccnc_0x162=None,
    ccnc_0x162_raw=None,
    adrv_0x200=None,
    adrv_0x200_raw=None,
    adrv_0x1ea=None,
    adrv_0x1ea_raw=None,
    lfahda_cluster=None,
    cruise_buttons_alt2=None,
    canfd_buttons=None,
    canfd_buttons_raw=None,
    scc_control=None,
    radar_state=None,
    model_v2=None,
    out=SimpleNamespace(
      vEgo=v_ms,
      vEgoRaw=v_ms,
      steeringAngleDeg=angle_deg,
      gearShifter=gear,
      canValid=can_valid,
      gasPressed=gas_pressed,
      brakePressed=False,
      brakeHoldActive=False,
      parkingBrake=False,
      steeringPressed=steering_pressed,
      standstill=(v_kph < 0.5),
      leftBlinker=False,
      rightBlinker=False,
      leftBlindspot=False,
      rightBlindspot=False,
      cruiseState=SimpleNamespace(available=True, enabled=True),
      exState=SimpleNamespace(navSpeedLimit=0),
    ),
  )


class TestSpasSteerFrameAndAssist(unittest.TestCase):
  def test_spas_steer_and_hazard_frame_encoding(self):
    f4 = spas.steer_frame(17, 4, 152.3, 0)
    self.assertEqual(f4.address, 0x165)
    self.assertEqual(f4.src, 0)
    self.assertEqual(len(f4.dat), 24)
    self.assertEqual(f4.dat[2], 17)
    self.assertEqual(f4.dat[3], 0x4B)
    self.assertEqual(f4.dat[11], 0x10)
    self.assertEqual(int.from_bytes(f4.dat[12:14], "little", signed=True), 1523)
    self.assertEqual(int.from_bytes(f4.dat[:2], "little"), spas.checksum(0x165, f4.dat))
    for i in range(4, 24):
      if i not in (11, 12, 13):
        self.assertEqual(f4.dat[i], 0)

    # Clamps to +/-450 deg and mode 3 zeros angle
    f5 = spas.steer_frame(18, 5, -520.0, 0)
    self.assertEqual(f5.dat[11], 0x14)
    self.assertEqual(int.from_bytes(f5.dat[12:14], "little", signed=True), -4500)
    f3 = spas.steer_frame(19, 3, 200.0, 0)
    self.assertEqual(f3.dat[11], 0x0C)
    self.assertEqual(int.from_bytes(f3.dat[12:14], "little", signed=True), 0)

    with self.assertRaises(ValueError):
      spas.steer_frame(0, 6, 0.0, 0)

    fh = spas.frame(0x16A, 33, "hazard", 0)
    self.assertEqual(len(fh.dat), 32)
    self.assertEqual(fh.dat[16], 0x20)
    self.assertEqual(int.from_bytes(fh.dat[:2], "little"), spas.checksum(0x16A, fh.dat))

  def test_spas_assist_entry_mode4_to_mode5_unwind_and_clean_exit(self):
    cp = _make_ev4_cp()
    ctrl = Ev4SpasSteerAssist(cp, SimpleNamespace(ECAN=0))
    now = 200.0
    mon = _make_ready_monitor(now)
    cc = SimpleNamespace(latActive=True)

    # Blocked when disabled (max_kph=0), too fast (>25 km/h), or wheel not near 150 deg ceiling
    cs_low_ang = _make_cs(v_kph=15.0, angle_deg=120.0, pa_mode=5, monitor=mon)
    self.assertEqual(ctrl.update(0, cc, cs_low_ang, 220.0, now=now, max_kph_override=25.0), (False, 0.0, []))
    cs_fast = _make_cs(v_kph=26.0, angle_deg=155.0, pa_mode=5, monitor=mon)
    self.assertEqual(ctrl.update(0, cc, cs_fast, 220.0, now=now, max_kph_override=25.0), (False, 0.0, []))
    cs_ok = _make_cs(v_kph=24.5, angle_deg=155.0, pa_mode=5, monitor=mon)
    self.assertEqual(ctrl.update(0, cc, cs_ok, 220.0, now=now, max_kph_override=0.0), (False, 0.0, []))

    # Enter at 24.5 km/h with actual=155 deg, target=260 deg
    for f in range(SPAS_ASSIST_ASK_FRAMES):
      t = now + f * 0.01
      if f % 2 == 0:
        _refresh_monitor(mon, t)
      owns, ang, msgs = ctrl.update(f, cc, cs_ok, 260.0, now=t, max_kph_override=25.0)
      self.assertTrue(owns)
      self.assertAlmostEqual(ang, 155.0, places=3)
      self.assertEqual(len(msgs), 1)
      self.assertEqual(msgs[0].dat[11], 0x10)  # mode 4 ask

    # Mode 5 ramps smoothly at SPAS_ASSIST_RATE_DEG_PER_TICK beyond 176.7 deg (up to 260 deg)
    f = SPAS_ASSIST_ASK_FRAMES
    t = now + f * 0.01
    _refresh_monitor(mon, t)
    owns, ang, msgs = ctrl.update(f, cc, cs_ok, 260.0, now=t, max_kph_override=25.0)
    self.assertTrue(owns)
    self.assertAlmostEqual(ang, 155.0 + SPAS_ASSIST_RATE_DEG_PER_TICK, places=3)
    self.assertEqual(msgs[0].dat[11], 0x14)  # mode 5 active

    # Hysteresis allows up to 26.5 km/h once active
    cs_hyst = _make_cs(v_kph=26.2, angle_deg=210.0, pa_mode=5, monitor=mon)
    owns, ang2, msgs2 = ctrl.update(f + 1, cc, cs_hyst, 260.0, now=t + 0.01, max_kph_override=25.0)
    self.assertTrue(owns)
    self.assertAlmostEqual(ang2, 155.0 + 2.0 * SPAS_ASSIST_RATE_DEG_PER_TICK, places=3)

    # Unwind preservation: target drops to 40 deg while actual is still 210 deg -> stays in SPAS to unwind smoothly!
    _refresh_monitor(mon, t + 0.02)
    owns, ang3, msgs3 = ctrl.update(f + 2, cc, cs_hyst, 40.0, now=t + 0.02, max_kph_override=25.0)
    self.assertTrue(owns)
    self.assertAlmostEqual(ang3, 155.0 + SPAS_ASSIST_RATE_DEG_PER_TICK, places=3)

    # Once actual drops below 165 deg AND target < 150 deg -> exits cleanly with mode 3 tail
    cs_unwound = _make_cs(v_kph=15.0, angle_deg=160.0, pa_mode=5, monitor=mon)
    owns, ang_exit, msgs_exit = ctrl.update(f + 3, cc, cs_unwound, 120.0, now=t + 0.03, max_kph_override=25.0)
    self.assertFalse(owns)
    self.assertEqual(len(msgs_exit), 1)
    self.assertEqual(msgs_exit[0].dat[11], 0x0C)  # mode 3 idle exit

  def test_spas_assist_mdps_rejection_fallback_and_cooldown(self):
    cp = _make_ev4_cp()
    ctrl = Ev4SpasSteerAssist(cp, SimpleNamespace(ECAN=0))
    now = 300.0
    mon = _make_ready_monitor(now)
    cc = SimpleNamespace(latActive=True)
    # MDPS stays in mode 3 (rejects SPAS1 steering)
    cs_reject = _make_cs(v_kph=22.0, angle_deg=155.0, pa_mode=3, monitor=mon)

    for f in range(SPAS_ASSIST_ECHO_WAIT_FRAMES + 1):
      t = now + f * 0.01
      if f % 2 == 0:
        _refresh_monitor(mon, t)
      owns, _, msgs = ctrl.update(f, cc, cs_reject, 220.0, now=t, max_kph_override=25.0)
      self.assertTrue(owns)
      self.assertEqual(len(msgs), 1)

    # Frame ECHO_WAIT + 1: MDPS echo still 3 -> immediate abort + mode 3 idle + cooldown
    f_rej = SPAS_ASSIST_ECHO_WAIT_FRAMES + 1
    t_rej = now + f_rej * 0.01
    _refresh_monitor(mon, t_rej)
    owns, _, msgs = ctrl.update(f_rej, cc, cs_reject, 220.0, now=t_rej, max_kph_override=25.0)
    self.assertFalse(owns)
    self.assertTrue(ctrl.last_mdps_rejected)
    self.assertEqual(len(msgs), 1)
    self.assertEqual(msgs[0].dat[11], 0x0C)

    # During 1.0 s cooldown, even with MDPS mode 4 it must NOT re-enter
    cs_ok = _make_cs(v_kph=15.0, angle_deg=160.0, pa_mode=4, monitor=mon)
    f_mid = f_rej + 50
    t_mid = now + f_mid * 0.01
    mon_mid = _make_ready_monitor(t_mid)
    cs_ok.spas_monitor = mon_mid
    owns_cd, _, _ = ctrl.update(f_mid, cc, cs_ok, 220.0, now=t_mid, max_kph_override=25.0)
    self.assertFalse(owns_cd)

    # After cooldown expires, 2nd attempt can re-enter; 2nd consecutive MDPS reject locks out session
    f_after = f_rej + SPAS_ASSIST_REJECT_COOLDOWN_FRAMES + 1
    t_after = now + f_after * 0.01
    cs_rej2 = _make_cs(v_kph=15.0, angle_deg=160.0, pa_mode=3, monitor=_make_ready_monitor(t_after))
    owns_after, _, msgs_after = ctrl.update(f_after, cc, cs_rej2, 220.0, now=t_after, max_kph_override=25.0)
    self.assertTrue(owns_after)
    self.assertEqual(msgs_after[0].dat[11], 0x10)
    for k in range(1, SPAS_ASSIST_ECHO_WAIT_FRAMES + 2):
      tk = t_after + k * 0.01
      if k % 2 == 0:
        _refresh_monitor(cs_rej2.spas_monitor, tk)
      owns_k, _, _ = ctrl.update(f_after + k, cc, cs_rej2, 220.0, now=tk, max_kph_override=25.0)
    self.assertFalse(owns_k)
    self.assertTrue(ctrl.session_rejected)

    # Drain remaining mode 3 exit tail frames
    for m in range(1, 4):
      tm = t_after + (SPAS_ASSIST_ECHO_WAIT_FRAMES + 1 + m) * 0.01
      if m % 2 == 0:
        _refresh_monitor(cs_rej2.spas_monitor, tm)
      owns_t, _, _ = ctrl.update(f_after + SPAS_ASSIST_ECHO_WAIT_FRAMES + 1 + m, cc, cs_rej2, 220.0, now=tm, max_kph_override=25.0)
      self.assertFalse(owns_t)

    # Even after cooldown expires with MDPS mode 4, session remains locked out
    f_lock = f_after + SPAS_ASSIST_ECHO_WAIT_FRAMES + SPAS_ASSIST_REJECT_COOLDOWN_FRAMES + 10
    t_lock = now + f_lock * 0.01
    cs_ok = _make_cs(v_kph=15.0, angle_deg=160.0, pa_mode=4, monitor=_make_ready_monitor(t_lock))
    owns_lock, _, msgs_lock = ctrl.update(f_lock, cc, cs_ok, 220.0, now=t_lock, max_kph_override=25.0)
    self.assertFalse(owns_lock)
    self.assertEqual(msgs_lock, [])

  def test_spas_assist_driver_override_debounce_and_gas_instant_exit(self):
    cp = _make_ev4_cp()
    ctrl = Ev4SpasSteerAssist(cp, SimpleNamespace(ECAN=0))
    now = 400.0
    mon = _make_ready_monitor(now)
    cc = SimpleNamespace(latActive=True)
    cs_ok = _make_cs(v_kph=12.0, angle_deg=155.0, pa_mode=5, monitor=mon)

    # Enter SPAS
    owns, _, _ = ctrl.update(0, cc, cs_ok, 240.0, now=now, max_kph_override=25.0)
    self.assertTrue(owns)

    # Brief steeringPressed (< 0.15 s) tolerated for wheel inertia; >= 0.15 s cancels cleanly
    cs_press = _make_cs(v_kph=12.0, angle_deg=160.0, pa_mode=5, steering_pressed=True, monitor=mon)
    for f in range(1, SPAS_ASSIST_OVERRIDE_FRAMES):
      t = now + f * 0.01
      if f % 2 == 0:
        _refresh_monitor(mon, t)
      owns, _, _ = ctrl.update(f, cc, cs_press, 240.0, now=t, max_kph_override=25.0)
      self.assertTrue(owns)
    t_ov = now + SPAS_ASSIST_OVERRIDE_FRAMES * 0.01
    _refresh_monitor(mon, t_ov)
    owns_ov, _, msgs_ov = ctrl.update(SPAS_ASSIST_OVERRIDE_FRAMES, cc, cs_press, 240.0, now=t_ov, max_kph_override=25.0)
    self.assertFalse(owns_ov)
    self.assertEqual(msgs_ov[0].dat[11], 0x0C)

    # Gas press cancels immediately (0 frames delay)
    f_re = SPAS_ASSIST_OVERRIDE_FRAMES + 5
    t_re = now + f_re * 0.01
    _refresh_monitor(mon, t_re)
    owns_re, _, _ = ctrl.update(f_re, cc, cs_ok, 240.0, now=t_re, max_kph_override=25.0)
    self.assertTrue(owns_re)
    cs_gas = _make_cs(v_kph=12.0, angle_deg=160.0, pa_mode=5, gas_pressed=True, monitor=mon)
    _refresh_monitor(mon, t_re + 0.01)
    owns_gas, _, msgs_gas = ctrl.update(f_re + 1, cc, cs_gas, 240.0, now=t_re + 0.01, max_kph_override=25.0)
    self.assertFalse(owns_gas)
    self.assertEqual(msgs_gas[0].dat[11], 0x0C)


class TestEv4ReverseAutoHazard(unittest.TestCase):
  def test_reverse_hazard_debounce_1ea_bit104_and_instant_off(self):
    cp = _make_ev4_cp()
    ctrl = Ev4ReverseHazardController(cp, SimpleNamespace(ECAN=0))
    now = 500.0
    cs_rev = _make_cs(v_kph=0.0, gear=structs.CarState.GearShifter.reverse)
    cs_drv = _make_cs(v_kph=0.0, gear=structs.CarState.GearShifter.drive)

    # Shifter pass-through P -> R (34 frames < 0.35 s) -> D must NOT trigger hazard
    for f in range(EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES - 1):
      h1ea, spas2 = ctrl.update(f, cs_rev, now=now + f * 0.01, mode_override=1)
      self.assertFalse(h1ea)
      self.assertEqual(spas2, [])
    h1ea, spas2 = ctrl.update(40, cs_drv, now=now + 0.40, mode_override=1)
    self.assertFalse(h1ea)
    self.assertEqual(ctrl.reverse_frames, 0)

    # Sustained Reverse (>= 35 frames = 0.35 s) turns ON 0x1EA hazard
    for f in range(EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES):
      h1ea, spas2 = ctrl.update(100 + f, cs_rev, now=now + 1.0 + f * 0.01, mode_override=1)
    self.assertTrue(h1ea)
    self.assertEqual(spas2, [])

    # Verify ADRV_0x1ea CAN packing sets bit 104 (byte 13 bit 0) with valid CRC16 when ON, clears to 0 when OFF
    packer = CANPacker("hyundai_canfd_generated")
    base_1ea = bytearray(32)
    base_1ea[2] = 7
    base_1ea[13] = 0x00
    crc = hyundaicanfd.hkg_can_fd_checksum(0x1EA, None, base_1ea)
    base_1ea[0], base_1ea[1] = crc & 0xFF, (crc >> 8) & 0xFF
    cs_rev.adrv_0x1ea = {}
    cs_rev.adrv_0x1ea_raw = bytes(base_1ea)
    cc_off = SimpleNamespace(enabled=False, latActive=False)
    hud = SimpleNamespace(leadVisible=False, leadDistanceBars=2, setSpeed=10.0)

    msgs_on = hyundaicanfd.create_ccnc_messages(
      cp, packer, SimpleNamespace(ECAN=0, CAM=2), 5, cc_off, cs_rev, hud, 0, 0, False, reverse_hazard=True,
    )
    msg_1ea_on = [m for m in msgs_on if m[0] == 0x1EA][0]
    self.assertEqual(msg_1ea_on[1][13] & 0x01, 1)
    self.assertEqual(int.from_bytes(msg_1ea_on[1][:2], "little"), hyundaicanfd.hkg_can_fd_checksum(0x1EA, None, msg_1ea_on[1]))

    # Leaving Reverse immediately turns hazard OFF (0 frames delay)
    h1ea_off, _ = ctrl.update(200, cs_drv, now=now + 2.0, mode_override=1)
    self.assertFalse(h1ea_off)
    msgs_off = hyundaicanfd.create_ccnc_messages(
      cp, packer, SimpleNamespace(ECAN=0, CAM=2), 10, cc_off, cs_rev, hud, 0, 0, False, reverse_hazard=False,
    )
    msg_1ea_off = [m for m in msgs_off if m[0] == 0x1EA][0]
    self.assertEqual(msg_1ea_off[1][13] & 0x01, 0)
    self.assertEqual(int.from_bytes(msg_1ea_off[1][:2], "little"), hyundaicanfd.hkg_can_fd_checksum(0x1EA, None, msg_1ea_off[1]))

    # Mode 0 (OFF) never turns ON even in sustained Reverse
    for f in range(EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES + 5):
      h_off, s_off = ctrl.update(300 + f, cs_rev, now=now + 3.0 + f * 0.01, mode_override=0)
      self.assertFalse(h_off)
      self.assertEqual(s_off, [])

  def test_reverse_hazard_mode2_spas2_and_off_tail(self):
    cp = _make_ev4_cp()
    ctrl = Ev4ReverseHazardController(cp, SimpleNamespace(ECAN=0))
    now = 600.0
    mon = _make_ready_monitor(now)
    cs_rev = _make_cs(v_kph=4.0, gear=structs.CarState.GearShifter.reverse, monitor=mon)
    cs_park = _make_cs(v_kph=0.0, gear=structs.CarState.GearShifter.park, monitor=mon)

    for f in range(EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES):
      t = now + f * 0.01
      if f % 2 == 0:
        _refresh_monitor(mon, t)
      h1ea, spas2 = ctrl.update(f, cs_rev, now=t, mode_override=2)
    self.assertFalse(h1ea)
    self.assertEqual(len(spas2), 1)
    self.assertEqual(spas2[0].address, 0x16A)
    self.assertEqual(spas2[0].dat[16], 0x20)  # BLINKER_CONTROL = 1 (hazards)

    # Shift to Park -> immediately emits off-tail (0x00) for EV4_REVERSE_HAZARD_OFF_TAIL_FRAMES
    off_count = 0
    for step in range(20):
      f = EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES + step
      t = now + f * 0.01
      if f % 2 == 0:
        _refresh_monitor(mon, t)
      h1ea, spas2 = ctrl.update(f, cs_park, now=t, mode_override=2)
      self.assertFalse(h1ea)
      if spas2:
        self.assertEqual(spas2[0].address, 0x16A)
        self.assertEqual(spas2[0].dat[16], 0x00)
        off_count += 1
    self.assertEqual(off_count, EV4_REVERSE_HAZARD_OFF_TAIL_FRAMES)

  def test_ntune_schema_and_web_sections_expose_new_options(self):
    defaults = ntune_defaults(GroupType.COMMON)
    self.assertEqual(defaults["ev4SpasSteerMaxKph"], 0.0)
    self.assertEqual(defaults["ev4ReverseAutoHazard"], 1.0)
    specs = {s["key"]: s for s in NTUNE_SCHEMA[GroupType.COMMON]}
    self.assertEqual(specs["ev4SpasSteerMaxKph"]["max"], 25.0)
    self.assertEqual(specs["ev4ReverseAutoHazard"]["choices"], [0.0, 1.0, 2.0])

    app_js = Path(__file__).resolve().parents[1] / "neokii" / "web_static" / "js" / "app.js"
    js_text = app_js.read_text(encoding="utf-8")
    self.assertIn("S.state?.schema", js_text)
    self.assertIn("ntuneKind === 'choice'", js_text)


if __name__ == "__main__":
  unittest.main()

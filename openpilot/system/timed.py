#!/usr/bin/env python3
import subprocess
import time
from typing import NoReturn

import openpilot.cereal.messaging as messaging
from openpilot.common import build_time
from openpilot.common.time_helpers import min_date, MAX_DATE, system_time_valid
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.gps import get_gps_location_service


def set_time(new_epoch: float) -> None:
  diff = abs(time.time() - new_epoch)  # noqa: TID251
  if diff < 10:
    cloudlog.debug(f"Time diff too small: {diff:.1f}s")
    return

  cloudlog.debug(f"Setting time to @{int(new_epoch)}")
  try:
    subprocess.run(["sudo", "date", "-u", "-s", f"@{int(new_epoch)}"], check=True)
  except subprocess.CalledProcessError:
    cloudlog.exception("timed.failed_setting_time")


class ClockSync:
  """A plausible calendar date alone does not confirm an offline boot clock."""

  def __init__(self) -> None:
    self.offset: float | None = None
    self.marker: int = 0
    self.next_save: float = 0.0

  def update(self, wall: float, boot: float, gps_epoch: float | None) -> bool:
    marker = build_time.network_sync_marker_ns()
    # /run is reset at boot. Do not reuse the same marker after an
    # unexplained clock step, even if the new date is in range.
    network = marker > 0 and marker != self.marker and -2 <= wall - marker / 1e9 <= boot + 2
    if marker:
      self.marker = marker
    gps = gps_epoch is not None and abs(wall - gps_epoch) < 10
    if network or gps:
      self.offset = wall - boot
    if self.offset is None or abs(wall - boot - self.offset) >= 10:
      self.offset = None
      return False
    if boot >= self.next_save:
      self.next_save = boot + 300
      try:
        build_time.remember_epoch(int(wall))
      except OSError:
        cloudlog.exception("timed.failed_saving_epoch")
    return True


def main() -> NoReturn:
  """
    timed has two responsibilities:
    - getting the current time from GPS (and persisting synced epoch for offline boots)
    - publishing the time in the logs

    AGNOS will also use NTP to update the time.
  """

  params = Params()
  gps_location_service = get_gps_location_service(params)

  pm = messaging.PubMaster(['clocks'])
  sm = messaging.SubMaster([gps_location_service])
  sync = ClockSync()
  while True:
    loop_start = time.monotonic()
    sm.update(1000)

    gps = sm[gps_location_service]
    gps_ok = (
      sm.updated[gps_location_service]
      and sm.valid[gps_location_service]
      and 0 <= (time.monotonic() - sm.logMonoTime[gps_location_service] / 1e9) <= 2.0
      and gps.hasFix
    )
    gps_epoch = (gps.unixTimestampMillis / 1000.0) if gps_ok else None
    if gps_epoch is not None and not (min_date().timestamp() < gps_epoch < MAX_DATE.timestamp()):
      gps_epoch = None
    if gps_epoch is not None:
      set_time(gps_epoch)

    msg = messaging.new_message('clocks')
    wall = time.time_ns()
    msg.valid = system_time_valid() and sync.update(wall / 1e9, msg.logMonoTime / 1e9, gps_epoch)
    msg.clocks.wallTimeNanos = wall
    pm.send('clocks', msg)

    if gps_epoch is not None:
      time.sleep(10)
    else:
      rem = 1.0 - (time.monotonic() - loop_start)
      if rem > 0.0:
        time.sleep(rem)


if __name__ == "__main__":
  main()

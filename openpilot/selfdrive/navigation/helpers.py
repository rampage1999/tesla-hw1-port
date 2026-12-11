import time
from typing import NamedTuple

FRESH_SECONDS = 2


class Position(NamedTuple):
  latitude: float
  longitude: float
  bearing: float | None  # degrees, None when unknown
  log_mono_time: int
  source: str


def latest_gps_source(sm) -> str | None:
  """The service with the freshest usable GPS fix, or None."""
  now = time.monotonic()
  sources = [s for s in ('gpsLocation', 'gpsLocationExternal')
             if sm.valid[s] and sm[s].hasFix and 0 <= now - sm.recv_time[s] < FRESH_SECONDS]
  return max(sources, key=lambda s: sm.logMonoTime[s]) if sources else None


def latest_position(sm) -> Position | None:
  """The device's GPS fix, or None.

  No carStateSP car-GPS fallback here: this fork's CarStateSP has no carGps fields.
  Car GPS on Tesla HW1 arrives via system/teslagpsd, which publishes gpsLocation."""
  source = latest_gps_source(sm)
  if source is not None:
    gps = sm[source]
    return Position(gps.latitude, gps.longitude, gps.bearingDeg, sm.logMonoTime[source], source)
  return None

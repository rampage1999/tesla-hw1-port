#!/usr/bin/env python3
"""Publish gpsLocation from the Tesla's own GPS, broadcast on the chassis CAN bus.

The comma four (mici) has no ublox and its Quectel GNSS (qcomgpsd) is dead on this
unit, so openpilot has no GPS. The car already broadcasts a fix on CAN:
  - 984 MCU_locationStatus: MCU_latitude (1e-6 deg), MCU_longitude (1e-6 deg),
    MCU_gpsAccuracy (0.2 m)
  - 760 UI_gpsVehicleSpeed: UI_gpsVehicleSpeed (0.00390625 km/h),
    UI_gpsVehicleHeading (0.0078125 deg), UI_gpsHDOP (0.1)
Both arrive at ~2 Hz. We decode them and publish `gpsLocation` (the service
plannerd/selfdrived/gps_fuser subscribe to when UbloxAvailable is false).
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog

ADDR_LOCATION = 984    # MCU_locationStatus
ADDR_GPS_SPEED = 760   # UI_gpsVehicleSpeed

SEND_INTERVAL = 0.4    # s; CAN broadcasts at ~2 Hz


def _signed(value: int, bits: int) -> int:
  return value - (1 << bits) if value & (1 << (bits - 1)) else value


def decode_location(dat) -> tuple[float, float, float]:
  """Return (lat_deg, lon_deg, horizontal_accuracy_m) from MCU_locationStatus."""
  d = int.from_bytes(bytes(dat), 'little')
  lat = _signed(d & ((1 << 28) - 1), 28) * 1e-6
  lon = _signed((d >> 28) & ((1 << 29) - 1), 29) * 1e-6
  accuracy = ((d >> 57) & 0x7F) * 0.2
  return lat, lon, accuracy


def decode_speed(dat) -> tuple[float, float, float]:
  """Return (speed_kph, heading_deg, hdop) from UI_gpsVehicleSpeed."""
  d = int.from_bytes(bytes(dat), 'little')
  speed_kph = ((d >> 24) & 0xFFFF) * 0.00390625
  heading_deg = ((d >> 8) & 0xFFFF) * 0.0078125
  hdop = (d & 0xFF) * 0.1
  return speed_kph, heading_deg, hdop


def main() -> None:
  pm = messaging.PubMaster(['gpsLocation'])
  sm = messaging.SubMaster(['can', 'carState'])
  rk = Ratekeeper(2, print_delay_threshold=None)

  lat = lon = accuracy = None
  speed_kph = heading_deg = hdop = 0.0
  speed_mps = None
  last_send = 0.0
  last_fix = 0.0

  while True:
    sm.update()
    for c in sm['can']:
      try:
        if c.address == ADDR_LOCATION:
          lat, lon, accuracy = decode_location(c.dat)
          last_fix = time.monotonic()
        elif c.address == ADDR_GPS_SPEED:
          speed_kph, heading_deg, hdop = decode_speed(c.dat)
      except Exception:
        cloudlog.exception('teslagpsd decode failed')

    # SubMaster['can'] only exposes the NEWEST can message per update, so 760 is
    # missed most cycles while the car is streaming; take speed from carState
    # (100 Hz, always current) and keep 760 only for heading.
    try:
      if sm.updated.get('carState'):
        speed_mps = max(float(sm['carState'].vEgo), 0.0)
    except Exception:
      cloudlog.exception('teslagpsd carState read failed')

    now = time.monotonic()
    # the car stops broadcasting MCU_locationStatus when it sleeps; do not keep
    # publishing a stale position
    have_fix = (lat is not None and abs(lat) <= 90 and abs(lon) <= 180
                and (abs(lat) > 1e-4 or abs(lon) > 1e-4)
                and now - last_fix < 2.0)
    if have_fix and now - last_send >= SEND_INTERVAL:
      msg = messaging.new_message('gpsLocation', valid=True)
      g = msg.gpsLocation
      g.flags = 0
      g.latitude = lat
      g.longitude = lon
      g.altitude = 0.0
      g.speed = speed_mps if speed_mps is not None else speed_kph / 3.6
      g.bearingDeg = heading_deg
      # gps_fuser rejects samples with speedAccuracy <= 0 or accuracy <= 0, so give
      # it plausible errors: MCU accuracy is usually present, else fall back to HDOP.
      g.horizontalAccuracy = accuracy if accuracy and accuracy > 0 else max(max(hdop, 0.1) * 2.5, 2.0)
      g.unixTimestampMillis = int(time.time() * 1000)
      g.source = log.GpsLocationData.SensorSource.car
      g.vNED = [0.0, 0.0, 0.0]
      g.verticalAccuracy = 0.0
      # 0 disables heading fusion (needs 0 < bearingAccuracyDeg < 10)
      g.bearingAccuracyDeg = 5.0
      g.speedAccuracy = 1.0
      g.hasFix = True
      g.satelliteCount = 0
      pm.send('gpsLocation', msg)
      last_send = now

    rk.keep_time()


if __name__ == '__main__':
  main()

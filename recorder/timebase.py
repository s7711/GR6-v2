"""Every record carries both clocks - see recorder-prd.md's "What a
recording holds". The boresight capture carried only Pi time, and the
offset had to be recovered by hand.

  * `mono`: Pi time.monotonic(). The camera stamps frames with it
    (SensorTimestamp) and drive stamps its feed with it.
  * `gps_s`: GPS seconds since the GPS epoch (1980-01-06), from oxts-nav's
    `connection['timeOffset']`, the same conversion as
    ncomrx.machine_time_to_gps. GPS time has no leap seconds.
"""

import datetime

GPS_EPOCH = datetime.datetime(1980, 1, 6, tzinfo=datetime.timezone.utc)


def mono_to_gps_s(mono, time_offset):
    """None until oxts-nav has published a timeOffset (no xNAV yet)."""
    if mono is None or time_offset is None:
        return None
    return mono + time_offset


def gps_datetime_to_gps_s(gps_time):
    """ncomrx's GpsTime (a datetime on the GPS scale, labelled UTC) as
    GPS seconds - the scale mono_to_gps_s gives."""
    if gps_time is None:
        return None
    if gps_time.tzinfo is None:
        gps_time = gps_time.replace(tzinfo=datetime.timezone.utc)
    return (gps_time - GPS_EPOCH).total_seconds()


def stamp(mono, time_offset, wall):
    """The time fields every record starts with."""
    return {"t": wall, "mono": mono, "gps_s": mono_to_gps_s(mono, time_offset)}

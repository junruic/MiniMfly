"""Explicit rectangular target bounds shared by mission and payload nodes."""
import math


def target_in_bounds(target, bounds):
    """Bounds are [min_lat, max_lat, min_lon, max_lon], inclusive.

    The default zero-sized rectangle permits no targets. This application
    check does not replace the flight controller's geofence.
    """
    if not isinstance(target, dict) or len(bounds) != 4:
        return False
    lat, lon = target.get("lat"), target.get("lon")
    if any(type(value) not in (int, float) or not math.isfinite(value)
           for value in (*bounds, lat, lon)):
        return False
    min_lat, max_lat, min_lon, max_lon = bounds
    if not (-90 <= min_lat < max_lat <= 90
            and -180 <= min_lon < max_lon <= 180):
        return False
    return min_lat <= lat <= max_lat and min_lon <= lon <= max_lon

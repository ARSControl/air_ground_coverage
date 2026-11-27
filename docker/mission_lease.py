"""Validate a short-lived timed-mission command-stream lease."""

import math


def lease_expiry(packet, scenario_hash, vehicle_id, now, clock_skew=0.0):
    """Return the accepted expiry or zero to revoke permission."""
    try:
        if (
            packet["scenario_hash"] != scenario_hash
            or packet["enabled"] is not True
            or not isinstance(packet["session"], str)
            or not packet["session"]
            or vehicle_id not in packet["vehicle_ids"]
        ):
            return 0.0
        stamp, expiry = float(packet["timestamp"]), float(packet["expires_at"])
        if (
            not all(math.isfinite(x) for x in (stamp, expiry, now, clock_skew))
            or not 0 <= clock_skew
            or not stamp <= now + clock_skew
            or not now < expiry
            or not 0 < expiry - stamp <= 0.75
        ):
            return 0.0
        return expiry
    except (KeyError, TypeError, ValueError, OverflowError):
        return 0.0


def mission_session(packet, scenario_hash, vehicle_ids, now, clock_skew=0.0):
    """Return the session of a valid, enabled lease covering exactly the team, else None."""
    try:
        ids = packet["vehicle_ids"]
        if not isinstance(ids, list) or set(ids) != set(vehicle_ids) or not vehicle_ids:
            return None
        if all(lease_expiry(packet, scenario_hash, v, now, clock_skew) > 0 for v in vehicle_ids):
            return packet["session"]
    except (KeyError, TypeError):
        pass
    return None

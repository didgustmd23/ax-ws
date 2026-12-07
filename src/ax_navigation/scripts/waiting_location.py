"""Resolve a D-registered wait to a map goal using approved B3 geometry."""
from math import atan2, cos, hypot, isfinite, pi, sin


def checked_bounds(zone):
    x0, y0, x1, y1 = zone['bounds']
    if not all(isfinite(v) for v in (x0, y0, x1, y1)) or not (x0 < x1 and y0 < y1):
        raise ValueError('Invalid B3 zone bounds')
    return x0, y0, x1, y1


def waiting_goal(location, *, map_revision, location_revision, role, regions, footprint):
    """Return x, y, yaw. D still owns dispatch, occupancy and transit permission."""
    if (location.purpose != 'WAIT' or location.state != location.AVAILABLE
            or location.reservation_id or not location_revision
            or location.location_revision != location_revision):
        raise ValueError('Waiting location is unavailable or has changed')
    if not map_revision or location.map_revision != map_revision or regions.get('map_revision') != map_revision:
        raise ValueError(f'Waiting map revision mismatch: requested={map_revision}, '
                         f'location={location.map_revision}, regions={regions.get("map_revision")}')
    if regions.get('approved') is not True or regions.get('frame_id') != 'map':
        raise ValueError('Approved B3 geometry for this map revision is required')
    if role not in ('MANIPULATOR', 'TRANSPORTER'):
        raise ValueError('Unknown robot role')
    stops = [stop for stop in location.stop_poses if stop.robot_role == role]
    if len(stops) != 1 or stops[0].pose.header.frame_id != 'map':
        raise ValueError('Exactly one role-specific map stop pose is required')
    stop = stops[0]
    pos, q = stop.pose.pose.position, stop.pose.pose.orientation
    margin = stop.position_tolerance_m
    yaw_margin = stop.yaw_tolerance_rad
    if (not all(isfinite(v) for v in (pos.x, pos.y, pos.z, q.x, q.y, q.z, q.w, margin, yaw_margin))
            or abs(pos.z) > 1e-6 or abs(q.x) > 1e-6 or abs(q.y) > 1e-6
            or abs(hypot(q.z, q.w) - 1) > 1e-5
            or margin <= 0 or not 0 < yaw_margin <= pi):
        raise ValueError('Invalid planar stop pose or tolerances')
    if len(footprint) < 3 or not all(isfinite(v) for point in footprint for v in point):
        raise ValueError('A finite robot footprint is required')
    yaw = atan2(2 * q.z * q.w, 1 - 2 * q.z * q.z)
    c, s = cos(yaw), sin(yaw)
    xy = [(pos.x + c * x - s * y, pos.y + s * x + c * y) for x, y in footprint]
    pad = margin + 2 * max(hypot(x, y) for x, y in footprint) * sin(yaw_margin / 2)
    xs, ys = zip(*xy)
    x0, y0, x1, y1 = min(xs) - pad, min(ys) - pad, max(xs) + pad, max(ys) + pad
    entries = regions['regions']
    zones = [zone for zone in entries if zone['id'] == location.location_id and zone['kind'] == 'waiting']
    if len(zones) != 1:
        raise ValueError('Registered waiting zone is missing or ambiguous')
    a, b, d, e = checked_bounds(zones[0])
    if not (a < x0 <= x1 < d and b < y0 <= y1 < e):
        raise ValueError('Robot footprint and tolerance exceed waiting zone')
    for zone in entries:
        if zone['kind'] in ('approach', 'corridor', 'workstation'):
            a, b, d, e = checked_bounds(zone)
            if x0 <= d and x1 >= a and y0 <= e and y1 >= b:
                raise ValueError('Waiting footprint overlaps a protected area')
    return pos.x, pos.y, yaw

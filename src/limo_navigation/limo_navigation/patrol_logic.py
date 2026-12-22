"""Pure waypoint-patrol logic, independent of ROS for unit testing."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Waypoint:
    """A named 2D goal pose in the map frame."""

    name: str
    x: float
    y: float
    yaw_deg: float = 0.0

    @property
    def yaw_rad(self) -> float:
        return math.radians(self.yaw_deg)

    def quaternion(self):
        """Return (x, y, z, w) for a planar yaw rotation."""
        half = self.yaw_rad / 2.0
        return (0.0, 0.0, math.sin(half), math.cos(half))


def parse_waypoints(text):
    """Parse 'name,x,y,yaw_deg; name2,x,y,yaw_deg' into Waypoints.

    yaw_deg may be omitted. Raises ValueError on malformed input so a
    bad launch parameter fails loudly instead of patrolling nowhere.
    """
    waypoints = []
    for chunk in text.split(';'):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = [part.strip() for part in chunk.split(',')]
        if len(parts) not in (3, 4) or not parts[0]:
            raise ValueError(f'invalid waypoint: {chunk!r}')
        try:
            x, y = float(parts[1]), float(parts[2])
            yaw = float(parts[3]) if len(parts) == 4 else 0.0
        except ValueError as error:
            raise ValueError(f'invalid waypoint numbers: {chunk!r}') from error
        waypoints.append(Waypoint(parts[0], x, y, yaw))
    if not waypoints:
        raise ValueError('at least one waypoint is required')
    return waypoints


class PatrolSequencer:
    """Cycles through waypoints, skipping goals that fail repeatedly."""

    def __init__(self, waypoints, max_retries=1, loop=True):
        if not waypoints:
            raise ValueError('at least one waypoint is required')
        self._waypoints = list(waypoints)
        self._max_retries = max_retries
        self._loop = loop
        self._index = 0
        self._retries = 0
        self._finished = False
        self.visited = []
        self.skipped = []

    @property
    def current(self):
        return None if self._finished else self._waypoints[self._index]

    @property
    def finished(self):
        return self._finished

    def report_success(self):
        """Mark the current goal reached and advance. Returns next goal."""
        self.visited.append(self.current.name)
        return self._advance()

    def report_failure(self):
        """Retry the current goal, then skip it. Returns next goal."""
        if self._retries < self._max_retries:
            self._retries += 1
            return self.current
        self.skipped.append(self.current.name)
        return self._advance()

    def _advance(self):
        self._retries = 0
        self._index += 1
        if self._index >= len(self._waypoints):
            if self._loop:
                self._index = 0
            else:
                self._finished = True
                return None
        return self.current


def nearest_obstacle_ahead(ranges, angle_min, angle_increment,
                           sector_deg=60.0, max_range=12.0):
    """Closest valid lidar return inside a forward sector, in metres.

    Returns None when the sector is clear. NaN/inf readings and returns
    beyond max_range are ignored, matching LaserScan conventions.
    """
    half_sector = math.radians(sector_deg) / 2.0
    closest = None
    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        # Normalise to [-pi, pi] so the sector test works for any scan layout.
        angle = (angle + math.pi) % (2.0 * math.pi) - math.pi
        if abs(angle) > half_sector:
            continue
        if distance is None or math.isnan(distance) or math.isinf(distance):
            continue
        if distance <= 0.0 or distance > max_range:
            continue
        if closest is None or distance < closest:
            closest = distance
    return closest


def safety_stop_required(closest_distance, stop_distance=0.35,
                         clear_distance=0.50, currently_stopped=False):
    """Hysteresis stop decision so the robot does not chatter at a wall."""
    if closest_distance is None:
        return False
    if currently_stopped:
        return closest_distance < clear_distance
    return closest_distance < stop_distance

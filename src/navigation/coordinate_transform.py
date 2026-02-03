"""
Coordinate Transformation for Relative-to-Start (RTS) Missions

Handles conversion between:
- GPS coordinates (WGS84 lat/lon)
- Local NED frame (North-East-Down, meters from origin)
- MAVLink MISSION_ITEM_INT coordinates
"""

import math
from dataclasses import dataclass
from typing import Tuple, Optional


# Earth constants for coordinate conversion
EARTH_RADIUS_M = 6371000.0  # meters
METERS_PER_DEG_LAT = 111320.0  # Approximate meters per degree latitude


@dataclass
class RTSOrigin:
    """
    Relative-to-Start origin point.
    
    Captured at ARM time, this becomes the (0,0) reference
    for all mission waypoints.
    """
    latitude: float = 0.0   # Degrees
    longitude: float = 0.0  # Degrees
    altitude: float = 0.0   # Meters MSL
    heading: float = 0.0    # Radians, 0 = North
    
    # Precomputed for efficiency
    _cos_lat: float = 1.0
    _meters_per_deg_lon: float = METERS_PER_DEG_LAT
    
    def __post_init__(self):
        """Precompute latitude-dependent values."""
        self._cos_lat = math.cos(math.radians(self.latitude))
        self._meters_per_deg_lon = METERS_PER_DEG_LAT * self._cos_lat
    
    @classmethod
    def from_gps(
        cls,
        latitude: float,
        longitude: float,
        altitude: float = 0.0,
        heading: float = 0.0
    ) -> "RTSOrigin":
        """
        Create origin from GPS coordinates.
        
        Args:
            latitude: Degrees
            longitude: Degrees  
            altitude: Meters MSL
            heading: Radians
            
        Returns:
            RTSOrigin instance
        """
        return cls(
            latitude=latitude,
            longitude=longitude,
            altitude=altitude,
            heading=heading,
        )


class CoordinateTransform:
    """
    Coordinate transformation utilities.
    
    Provides conversion between GPS and local NED coordinates
    relative to an RTS origin.
    """
    
    def __init__(self, origin: Optional[RTSOrigin] = None):
        """
        Initialize transformer.
        
        Args:
            origin: RTS origin point. Can be set later with set_origin().
        """
        self._origin = origin
    
    def set_origin(self, origin: RTSOrigin) -> None:
        """Set the RTS origin."""
        self._origin = origin
    
    def set_origin_from_gps(
        self,
        latitude: float,
        longitude: float,
        altitude: float = 0.0,
        heading: float = 0.0
    ) -> RTSOrigin:
        """
        Set origin from GPS coordinates.
        
        Args:
            latitude: Degrees
            longitude: Degrees
            altitude: Meters MSL
            heading: Radians
            
        Returns:
            Created RTSOrigin
        """
        self._origin = RTSOrigin.from_gps(latitude, longitude, altitude, heading)
        return self._origin
    
    @property
    def origin(self) -> Optional[RTSOrigin]:
        """Get current origin."""
        return self._origin
    
    def gps_to_local(
        self,
        latitude: float,
        longitude: float,
        altitude: float = 0.0
    ) -> Tuple[float, float, float]:
        """
        Convert GPS to local NED coordinates.
        
        Args:
            latitude: Degrees
            longitude: Degrees
            altitude: Meters MSL
            
        Returns:
            (x, y, z) in meters from origin (NED frame)
        """
        if self._origin is None:
            raise ValueError("Origin not set. Call set_origin() first.")
        
        # Latitude difference -> North (x)
        lat_diff = latitude - self._origin.latitude
        x = lat_diff * METERS_PER_DEG_LAT
        
        # Longitude difference -> East (y)
        lon_diff = longitude - self._origin.longitude
        y = lon_diff * self._origin._meters_per_deg_lon
        
        # Altitude difference -> Down (z, inverted)
        z = self._origin.altitude - altitude  # Positive z = down
        
        return (x, y, z)
    
    def local_to_gps(
        self,
        x: float,
        y: float,
        z: float = 0.0
    ) -> Tuple[float, float, float]:
        """
        Convert local NED to GPS coordinates.
        
        Args:
            x: North offset in meters
            y: East offset in meters
            z: Down offset in meters (positive = below origin)
            
        Returns:
            (latitude, longitude, altitude) in degrees/meters
        """
        if self._origin is None:
            raise ValueError("Origin not set. Call set_origin() first.")
        
        # North -> latitude
        lat_diff = x / METERS_PER_DEG_LAT
        latitude = self._origin.latitude + lat_diff
        
        # East -> longitude
        lon_diff = y / self._origin._meters_per_deg_lon
        longitude = self._origin.longitude + lon_diff
        
        # Down -> altitude (inverted)
        altitude = self._origin.altitude - z
        
        return (latitude, longitude, altitude)
    
    def mavlink_to_local(
        self,
        lat_int: int,
        lon_int: int,
        alt_mm: int
    ) -> Tuple[float, float, float]:
        """
        Convert MAVLink MISSION_ITEM_INT coordinates to local NED.
        
        MAVLink uses:
        - lat/lon as int32 in degrees * 1e7
        - altitude in mm
        
        Args:
            lat_int: Latitude * 1e7
            lon_int: Longitude * 1e7
            alt_mm: Altitude in mm
            
        Returns:
            (x, y, z) in meters from origin
        """
        latitude = lat_int / 1e7
        longitude = lon_int / 1e7
        altitude = alt_mm / 1000.0
        
        return self.gps_to_local(latitude, longitude, altitude)
    
    def local_to_mavlink(
        self,
        x: float,
        y: float,
        z: float = 0.0
    ) -> Tuple[int, int, int]:
        """
        Convert local NED to MAVLink MISSION_ITEM_INT format.
        
        Args:
            x: North offset in meters
            y: East offset in meters
            z: Down offset in meters
            
        Returns:
            (lat_int, lon_int, alt_mm)
        """
        lat, lon, alt = self.local_to_gps(x, y, z)
        
        lat_int = int(lat * 1e7)
        lon_int = int(lon * 1e7)
        alt_mm = int(alt * 1000)
        
        return (lat_int, lon_int, alt_mm)
    
    @staticmethod
    def distance(x1: float, y1: float, x2: float, y2: float) -> float:
        """
        Calculate distance between two local positions.
        
        Args:
            x1, y1: First position (meters)
            x2, y2: Second position (meters)
            
        Returns:
            Distance in meters
        """
        dx = x2 - x1
        dy = y2 - y1
        return math.sqrt(dx * dx + dy * dy)
    
    @staticmethod
    def bearing(x1: float, y1: float, x2: float, y2: float) -> float:
        """
        Calculate bearing from point 1 to point 2.
        
        Args:
            x1, y1: From position (meters)
            x2, y2: To position (meters)
            
        Returns:
            Bearing in radians (0 = North, positive = clockwise)
        """
        dx = x2 - x1
        dy = y2 - y1
        return math.atan2(dy, dx)
    
    @staticmethod
    def gps_distance(
        lat1: float, lon1: float,
        lat2: float, lon2: float
    ) -> float:
        """
        Calculate distance between two GPS points using Haversine.
        
        Args:
            lat1, lon1: First point (degrees)
            lat2, lon2: Second point (degrees)
            
        Returns:
            Distance in meters
        """
        lat1_rad = math.radians(lat1)
        lat2_rad = math.radians(lat2)
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        
        a = (math.sin(dlat / 2) ** 2 +
             math.cos(lat1_rad) * math.cos(lat2_rad) *
             math.sin(dlon / 2) ** 2)
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        
        return EARTH_RADIUS_M * c


def transform_waypoint_list(
    waypoints: list,
    origin: RTSOrigin
) -> list:
    """
    Transform a list of waypoints from MAVLink format to local NED.
    
    Args:
        waypoints: List of dicts with 'lat', 'lon', 'alt' keys
        origin: RTS origin
        
    Returns:
        List of dicts with 'x', 'y', 'z' keys (meters from origin)
    """
    transform = CoordinateTransform(origin)
    result = []
    
    for wp in waypoints:
        x, y, z = transform.gps_to_local(
            wp.get('lat', 0),
            wp.get('lon', 0),
            wp.get('alt', 0)
        )
        result.append({
            'x': x,
            'y': y,
            'z': z,
            'seq': wp.get('seq', len(result)),
        })
    
    return result

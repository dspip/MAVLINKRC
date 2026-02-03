"""
Virtual Vehicle Abstract Base Class

Implements the Strategy Pattern for vehicle abstraction.
Each concrete driver (Zsibot, Skydroid) implements this interface.
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from enum import IntEnum, auto
from typing import Optional, Tuple
import time
import threading


class VehicleMode(IntEnum):
    """Vehicle operational modes mapped to MAVLink modes."""
    DISARMED = 0
    MANUAL = auto()      # Direct joystick control
    HOLD = auto()        # Stop and hold position
    MISSION = auto()     # Autonomous waypoint execution
    RTL = auto()         # Return to launch (snapshot origin)
    EMERGENCY = auto()   # E-stop active


@dataclass
class VehicleState:
    """Current state of a virtual vehicle."""
    # Identity
    system_id: int = 1
    component_id: int = 1
    
    # Position (NED frame, meters from origin)
    x: float = 0.0          # North
    y: float = 0.0          # East
    z: float = 0.0          # Down (always 0 for ground vehicles)
    
    # Orientation (radians)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0        # Heading, 0 = North, positive = clockwise
    
    # Velocity (m/s)
    vx: float = 0.0         # Forward velocity
    vy: float = 0.0         # Lateral velocity
    vz: float = 0.0         # Vertical (always 0)
    yaw_rate: float = 0.0   # Rotation rate (rad/s)
    
    # GPS (raw)
    latitude: float = 0.0   # Degrees
    longitude: float = 0.0  # Degrees
    altitude: float = 0.0   # Meters MSL
    gps_fix: int = 0        # 0=no fix, 3=3D fix
    satellites: int = 0
    
    # System status
    mode: VehicleMode = VehicleMode.DISARMED
    armed: bool = False
    battery_voltage: float = 0.0
    battery_percent: int = 0
    
    # Timestamps
    last_update: float = field(default_factory=time.time)
    last_command: float = field(default_factory=time.time)
    
    # RTS Origin (captured on ARM)
    origin_lat: Optional[float] = None
    origin_lon: Optional[float] = None
    origin_yaw: Optional[float] = None


@dataclass
class VelocityCommand:
    """Velocity command to send to vehicle."""
    vx: float = 0.0         # Forward (m/s)
    vy: float = 0.0         # Lateral (m/s)
    yaw_rate: float = 0.0   # Rotation (rad/s)
    
    def is_zero(self) -> bool:
        """Check if this is a stop command."""
        return abs(self.vx) < 0.01 and abs(self.vy) < 0.01 and abs(self.yaw_rate) < 0.01


class VirtualVehicle(ABC):
    """
    Abstract base class for all virtual vehicles.
    
    Implements the Strategy Pattern - each hardware type provides
    a concrete implementation that handles protocol-specific details.
    """
    
    # Vehicle type constants (MAV_TYPE)
    MAV_TYPE_GROUND_ROVER = 10
    
    # MAVLink autopilot type
    MAV_AUTOPILOT_GENERIC = 0
    
    def __init__(
        self,
        system_id: int,
        ip_address: str,
        name: str = "Vehicle",
        max_velocity: float = 1.0,
        max_yaw_rate: float = 0.785,  # 45 deg/s in rad
    ):
        """
        Initialize virtual vehicle.
        
        Args:
            system_id: MAVLink system ID
            ip_address: Vehicle network address
            name: Human-readable name
            max_velocity: Maximum linear velocity (m/s)
            max_yaw_rate: Maximum rotation rate (rad/s)
        """
        self.system_id = system_id
        self.ip_address = ip_address
        self.name = name
        self.max_velocity = max_velocity
        self.max_yaw_rate = max_yaw_rate
        
        # State management
        self.state = VehicleState(system_id=system_id)
        self._state_lock = threading.RLock()
        
        # Connection status
        self._connected = False
        self._last_heartbeat = 0.0
        
    @property
    def connected(self) -> bool:
        """Check if vehicle is connected (heartbeat within 2s)."""
        return self._connected and (time.time() - self._last_heartbeat) < 2.0
    
    @abstractmethod
    async def connect(self) -> bool:
        """
        Establish connection to the vehicle hardware.
        
        Returns:
            True if connection successful
        """
        pass
    
    @abstractmethod
    async def disconnect(self) -> None:
        """Close connection to vehicle hardware."""
        pass
    
    @abstractmethod
    async def send_velocity(self, cmd: VelocityCommand) -> bool:
        """
        Send velocity command to vehicle.
        
        Args:
            cmd: Velocity command (vx, vy, yaw_rate)
            
        Returns:
            True if command sent successfully
        """
        pass
    
    @abstractmethod
    async def send_stop(self) -> bool:
        """
        Send immediate stop command (zero velocity).
        
        This should be the fastest path to stopping the vehicle.
        
        Returns:
            True if stop command sent successfully
        """
        pass
    
    @abstractmethod
    async def request_telemetry(self) -> Optional[VehicleState]:
        """
        Request current telemetry from vehicle.
        
        Returns:
            Updated vehicle state, or None if unavailable
        """
        pass
    
    def arm(self) -> bool:
        """
        Arm the vehicle and capture RTS origin.
        
        Returns:
            True if arm successful
        """
        with self._state_lock:
            if self.state.gps_fix >= 3:
                # Capture origin for RTS missions
                self.state.origin_lat = self.state.latitude
                self.state.origin_lon = self.state.longitude
                self.state.origin_yaw = self.state.yaw
                self.state.armed = True
                self.state.mode = VehicleMode.MANUAL
                return True
            else:
                # Allow arming without GPS, but warn
                self.state.origin_lat = self.state.latitude
                self.state.origin_lon = self.state.longitude
                self.state.origin_yaw = self.state.yaw
                self.state.armed = True
                self.state.mode = VehicleMode.MANUAL
                return True
    
    def disarm(self) -> bool:
        """
        Disarm the vehicle.
        
        Returns:
            True if disarm successful
        """
        with self._state_lock:
            self.state.armed = False
            self.state.mode = VehicleMode.DISARMED
            return True
    
    def set_mode(self, mode: VehicleMode) -> bool:
        """
        Set vehicle operational mode.
        
        Args:
            mode: Target mode
            
        Returns:
            True if mode change successful
        """
        with self._state_lock:
            if not self.state.armed and mode != VehicleMode.DISARMED:
                return False
            self.state.mode = mode
            return True
    
    def get_state(self) -> VehicleState:
        """Get copy of current vehicle state."""
        with self._state_lock:
            return VehicleState(**self.state.__dict__)
    
    def update_state(self, **kwargs) -> None:
        """Update vehicle state fields."""
        with self._state_lock:
            for key, value in kwargs.items():
                if hasattr(self.state, key):
                    setattr(self.state, key, value)
            self.state.last_update = time.time()
    
    def get_local_position(self) -> Tuple[float, float, float]:
        """
        Get position relative to RTS origin.
        
        Returns:
            (x, y, yaw) in NED frame, meters from origin
        """
        with self._state_lock:
            if self.state.origin_lat is None:
                return (0.0, 0.0, self.state.yaw)
            
            # Convert GPS to local NED coordinates
            lat_diff = self.state.latitude - self.state.origin_lat
            lon_diff = self.state.longitude - self.state.origin_lon
            
            # Approximate conversion (valid for small distances)
            import math
            x = lat_diff * 111320.0  # meters per degree latitude
            y = lon_diff * 111320.0 * math.cos(math.radians(self.state.origin_lat))
            
            return (x, y, self.state.yaw)
    
    def heartbeat_received(self) -> None:
        """Mark that a heartbeat was received from this vehicle."""
        self._last_heartbeat = time.time()
        self._connected = True
    
    def __repr__(self) -> str:
        return f"{self.__class__.__name__}(id={self.system_id}, ip={self.ip_address}, name='{self.name}')"

"""
Configuration Management

Loads and validates configuration from YAML files.
"""

import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional
import yaml


@dataclass
class PIDConfig:
    """PID controller configuration."""
    kp: float = 0.8
    ki: float = 0.05
    kd: float = 0.1
    output_min: float = -1.0
    output_max: float = 1.0
    integral_max: float = 1.0


@dataclass
class NavigationConfig:
    """Navigation system configuration."""
    loop_rate_hz: float = 10.0
    position_pid: PIDConfig = field(default_factory=PIDConfig)
    heading_pid: PIDConfig = field(default_factory=lambda: PIDConfig(kp=1.2, ki=0.02, kd=0.15))
    waypoint_tolerance_m: float = 1.0  # meters
    heading_tolerance_rad: float = 0.1  # radians (~5.7 degrees)


@dataclass 
class VehicleConfig:
    """Individual vehicle configuration."""
    system_id: int
    ip_address: str
    name: str = "Vehicle"
    vehicle_type: str = "zsibot"  # zsibot or skydroid
    command_port: int = 5000
    telemetry_port: int = 5001
    max_velocity: float = 1.0  # m/s
    max_yaw_rate: float = 0.785  # rad/s (45 deg/s)


@dataclass
class MAVLinkConfig:
    """MAVLink communication configuration."""
    listen_ip: str = "0.0.0.0"
    listen_port: int = 14550
    gcs_ip: str = "192.168.10.100"
    gcs_port: int = 14550
    heartbeat_rate_hz: float = 1.0
    telemetry_rate_hz: float = 4.0


@dataclass
class SafetyConfig:
    """Safety system configuration."""
    watchdog_timeout_ms: int = 500
    heartbeat_timeout_ms: int = 2000
    latency_warning_ms: int = 100
    latency_critical_ms: int = 200
    enable_geofence: bool = False
    geofence_radius_m: float = 100.0


@dataclass
class VideoConfig:
    """Video streaming configuration."""
    default_codec: str = "h264"  # h264 or h265
    rtsp_port: int = 554


@dataclass
class JoystickConfig:
    """Joystick input configuration."""
    deadzone: float = 0.05  # 5%
    expo: float = 0.0  # Exponential curve (0 = linear)


@dataclass
class Config:
    """Main configuration container."""
    mavlink: MAVLinkConfig = field(default_factory=MAVLinkConfig)
    navigation: NavigationConfig = field(default_factory=NavigationConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    video: VideoConfig = field(default_factory=VideoConfig)
    joystick: JoystickConfig = field(default_factory=JoystickConfig)
    vehicles: List[VehicleConfig] = field(default_factory=list)
    
    @classmethod
    def load(cls, path: str) -> "Config":
        """
        Load configuration from YAML file.
        
        Args:
            path: Path to YAML config file
            
        Returns:
            Config instance
        """
        if not os.path.exists(path):
            raise FileNotFoundError(f"Config file not found: {path}")
        
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        
        return cls.from_dict(data)
    
    @classmethod
    def from_dict(cls, data: Dict) -> "Config":
        """
        Create config from dictionary.
        
        Args:
            data: Configuration dictionary
            
        Returns:
            Config instance
        """
        config = cls()
        
        if 'mavlink' in data:
            config.mavlink = MAVLinkConfig(**data['mavlink'])
        
        if 'navigation' in data:
            nav_data = data['navigation']
            if 'position_pid' in nav_data:
                nav_data['position_pid'] = PIDConfig(**nav_data['position_pid'])
            if 'heading_pid' in nav_data:
                nav_data['heading_pid'] = PIDConfig(**nav_data['heading_pid'])
            config.navigation = NavigationConfig(**nav_data)
        
        if 'safety' in data:
            config.safety = SafetyConfig(**data['safety'])
        
        if 'video' in data:
            config.video = VideoConfig(**data['video'])
        
        if 'joystick' in data:
            config.joystick = JoystickConfig(**data['joystick'])
        
        if 'vehicles' in data:
            config.vehicles = [
                VehicleConfig(**v) for v in data['vehicles']
            ]
        
        return config
    
    @classmethod
    def default(cls) -> "Config":
        """
        Create default configuration for the fleet.
        
        Returns:
            Config with default fleet topology
        """
        config = cls()
        
        # Default vehicle configuration
        config.vehicles = [
            # Roabox Cart
            VehicleConfig(
                system_id=1,
                ip_address="192.168.10.50",
                name="Roabox Cart",
                vehicle_type="skydroid",
                command_port=5500,
                max_velocity=2.0,
                max_yaw_rate=0.524,  # 30 deg/s
            ),
            # Zsibot Dogs
            VehicleConfig(
                system_id=11,
                ip_address="192.168.10.11",
                name="Zsibot Dog 1",
                vehicle_type="zsibot",
                max_velocity=1.0,
                max_yaw_rate=0.785,  # 45 deg/s
            ),
            VehicleConfig(
                system_id=12,
                ip_address="192.168.10.12",
                name="Zsibot Dog 2",
                vehicle_type="zsibot",
                max_velocity=1.0,
                max_yaw_rate=0.785,
            ),
            VehicleConfig(
                system_id=13,
                ip_address="192.168.10.13",
                name="Zsibot Dog 3",
                vehicle_type="zsibot",
                max_velocity=1.0,
                max_yaw_rate=0.785,
            ),
        ]
        
        return config
    
    def to_dict(self) -> Dict:
        """Convert config to dictionary."""
        import dataclasses
        
        def _to_dict(obj):
            if dataclasses.is_dataclass(obj):
                return {k: _to_dict(v) for k, v in dataclasses.asdict(obj).items()}
            elif isinstance(obj, list):
                return [_to_dict(item) for item in obj]
            return obj
        
        return _to_dict(self)
    
    def save(self, path: str) -> None:
        """
        Save configuration to YAML file.
        
        Args:
            path: Output file path
        """
        with open(path, 'w') as f:
            yaml.dump(self.to_dict(), f, default_flow_style=False)

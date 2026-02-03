"""
Skydroid RCSDK Driver

Implements control for the Roabox Cart via Skydroid RC system.
Maps VirtualVehicle interface to PWM channel commands.

Protocol Assumptions (see ASSUMPTIONS.md):
- PWM range: 1000-2000 μs with 1500 center
- Channel 1: Throttle (forward/reverse)
- Channel 3: Steering (left/right)
- Channels 6-8: Gimbal pan/tilt/zoom
"""

import asyncio
import struct
import logging
from typing import Optional, Dict
import socket

from ..core.virtual_vehicle import VirtualVehicle, VehicleState, VelocityCommand


logger = logging.getLogger(__name__)


class SkydroidProtocol:
    """Skydroid RC channel protocol."""
    
    # PWM limits
    PWM_MIN = 1000
    PWM_MAX = 2000
    PWM_CENTER = 1500
    PWM_RANGE = 500  # +/- from center
    
    # Channel assignments
    CH_THROTTLE = 1
    CH_STEERING = 3
    CH_MODE = 5
    CH_GIMBAL_PAN = 6
    CH_GIMBAL_TILT = 7
    CH_ZOOM = 8
    
    # Packet format (assumed UDP protocol)
    # [HEADER 0x5A 0xA5] [LEN] [CH1_H CH1_L] ... [CHn_H CHn_L] [CHECKSUM]
    HEADER = bytes([0x5A, 0xA5])
    NUM_CHANNELS = 16
    
    @classmethod
    def normalize_to_pwm(cls, value: float, reverse: bool = False) -> int:
        """
        Convert normalized value (-1 to 1) to PWM.
        
        Args:
            value: Normalized value (-1 to 1)
            reverse: If True, invert the direction
            
        Returns:
            PWM value (1000-2000)
        """
        if reverse:
            value = -value
        
        # Clamp to -1..1
        value = max(-1.0, min(1.0, value))
        
        # Map to PWM
        pwm = cls.PWM_CENTER + int(value * cls.PWM_RANGE)
        return max(cls.PWM_MIN, min(cls.PWM_MAX, pwm))
    
    @classmethod
    def pwm_to_normalize(cls, pwm: int) -> float:
        """
        Convert PWM to normalized value.
        
        Args:
            pwm: PWM value (1000-2000)
            
        Returns:
            Normalized value (-1 to 1)
        """
        return (pwm - cls.PWM_CENTER) / cls.PWM_RANGE
    
    @classmethod
    def build_channel_packet(cls, channels: Dict[int, int]) -> bytes:
        """
        Build channel command packet.
        
        Args:
            channels: Dict mapping channel number (1-16) to PWM value
            
        Returns:
            Complete packet bytes
        """
        # Initialize all channels to center
        channel_values = [cls.PWM_CENTER] * cls.NUM_CHANNELS
        
        # Set specified channels
        for ch, pwm in channels.items():
            if 1 <= ch <= cls.NUM_CHANNELS:
                channel_values[ch - 1] = pwm
        
        # Build payload
        payload = b''
        for pwm in channel_values:
            payload += struct.pack('>H', pwm)
        
        # Calculate checksum (sum of all bytes mod 256)
        length = len(payload)
        checksum = (length + sum(payload)) & 0xFF
        
        return cls.HEADER + bytes([length]) + payload + bytes([checksum])
    
    @classmethod
    def build_velocity_packet(
        cls,
        throttle: float,
        steering: float,
        channels: Optional[Dict[int, int]] = None
    ) -> bytes:
        """
        Build velocity command as channel values.
        
        Args:
            throttle: Forward/reverse (-1 to 1)
            steering: Left/right (-1 to 1)
            channels: Additional channel overrides
            
        Returns:
            Complete packet bytes
        """
        ch = channels.copy() if channels else {}
        ch[cls.CH_THROTTLE] = cls.normalize_to_pwm(throttle)
        ch[cls.CH_STEERING] = cls.normalize_to_pwm(steering)
        
        return cls.build_channel_packet(ch)


class SkydroidDriver(VirtualVehicle):
    """
    Skydroid-controlled Roabox Cart driver.
    
    Controls the cart via Skydroid RC channel commands.
    Also handles gimbal/PTZ control through dedicated channels.
    """
    
    def __init__(
        self,
        system_id: int = 1,
        ip_address: str = "192.168.10.50",
        name: str = "Roabox Cart",
        command_port: int = 5500,
        telemetry_port: int = 5501,
        max_velocity: float = 2.0,
        max_yaw_rate: float = 0.524,  # 30 deg/s
    ):
        """
        Initialize Skydroid driver.
        
        Args:
            system_id: MAVLink system ID
            ip_address: Cart IP address
            name: Human-readable name
            command_port: UDP port for commands
            telemetry_port: UDP port for telemetry
            max_velocity: Maximum linear velocity (m/s)
            max_yaw_rate: Maximum rotation rate (rad/s)
        """
        super().__init__(
            system_id=system_id,
            ip_address=ip_address,
            name=name,
            max_velocity=max_velocity,
            max_yaw_rate=max_yaw_rate,
        )
        
        self.command_port = command_port
        self.telemetry_port = telemetry_port
        
        # Current channel state
        self._channels: Dict[int, int] = {
            i: SkydroidProtocol.PWM_CENTER for i in range(1, 17)
        }
        
        # Gimbal state
        self._gimbal_pan: float = 0.0  # -1 to 1
        self._gimbal_tilt: float = 0.0
        self._zoom: float = 0.0
        
        # UDP socket
        self._socket: Optional[socket.socket] = None
    
    async def connect(self) -> bool:
        """
        Establish connection to Skydroid system.
        
        Returns:
            True if connection established
        """
        try:
            self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._socket.setblocking(False)
            
            self._connected = True
            logger.info(f"Connected to Skydroid at {self.ip_address}:{self.command_port}")
            
            # Send initial center values
            await self._send_channels()
            
            return True
            
        except Exception as e:
            logger.error(f"Failed to connect to Skydroid: {e}")
            return False
    
    async def disconnect(self) -> None:
        """Close connection to Skydroid system."""
        # Send center values before disconnecting
        if self._socket:
            self._channels = {i: SkydroidProtocol.PWM_CENTER for i in range(1, 17)}
            try:
                await self._send_channels()
            except:
                pass
            
            self._socket.close()
            self._socket = None
        
        self._connected = False
        logger.info("Disconnected from Skydroid")
    
    async def send_velocity(self, cmd: VelocityCommand) -> bool:
        """
        Send velocity command to cart.
        
        Converts velocity command to throttle/steering PWM values.
        
        Args:
            cmd: Velocity command
            
        Returns:
            True if command sent
        """
        if not self._socket:
            logger.warning("Not connected to Skydroid")
            return False
        
        # Convert velocity to normalized throttle/steering
        # vx -> throttle (forward/back)
        # yaw_rate -> steering (left/right)
        throttle = cmd.vx / self.max_velocity
        steering = cmd.yaw_rate / self.max_yaw_rate
        
        # Clamp
        throttle = max(-1.0, min(1.0, throttle))
        steering = max(-1.0, min(1.0, steering))
        
        # Update channels
        self._channels[SkydroidProtocol.CH_THROTTLE] = SkydroidProtocol.normalize_to_pwm(throttle)
        self._channels[SkydroidProtocol.CH_STEERING] = SkydroidProtocol.normalize_to_pwm(steering)
        
        # Send
        success = await self._send_channels()
        
        if success:
            self.update_state(
                vx=cmd.vx,
                yaw_rate=cmd.yaw_rate,
            )
            self.state.last_command = asyncio.get_event_loop().time()
        
        return success
    
    async def send_stop(self) -> bool:
        """
        Send immediate stop command.
        
        Returns:
            True if stop sent
        """
        if not self._socket:
            return False
        
        # Set throttle and steering to center
        self._channels[SkydroidProtocol.CH_THROTTLE] = SkydroidProtocol.PWM_CENTER
        self._channels[SkydroidProtocol.CH_STEERING] = SkydroidProtocol.PWM_CENTER
        
        # Send multiple times for reliability
        for _ in range(3):
            await self._send_channels()
        
        self.update_state(vx=0.0, vy=0.0, yaw_rate=0.0)
        logger.info("Stop command sent to Skydroid")
        return True
    
    async def request_telemetry(self) -> Optional[VehicleState]:
        """
        Request telemetry from cart.
        
        Note: Telemetry may come from GPS or other sensors on the cart.
        
        Returns:
            Current vehicle state
        """
        # For now, just return current state
        # In a real implementation, this would request data from the cart
        return self.get_state()
    
    async def set_gimbal(self, pan: float, tilt: float) -> bool:
        """
        Set gimbal position.
        
        Args:
            pan: Pan angle normalized (-1 to 1)
            tilt: Tilt angle normalized (-1 to 1)
            
        Returns:
            True if command sent
        """
        if not self._socket:
            return False
        
        self._gimbal_pan = max(-1.0, min(1.0, pan))
        self._gimbal_tilt = max(-1.0, min(1.0, tilt))
        
        self._channels[SkydroidProtocol.CH_GIMBAL_PAN] = SkydroidProtocol.normalize_to_pwm(self._gimbal_pan)
        self._channels[SkydroidProtocol.CH_GIMBAL_TILT] = SkydroidProtocol.normalize_to_pwm(self._gimbal_tilt)
        
        return await self._send_channels()
    
    async def set_zoom(self, zoom: float) -> bool:
        """
        Set camera zoom level.
        
        Args:
            zoom: Zoom level normalized (0 to 1)
            
        Returns:
            True if command sent
        """
        if not self._socket:
            return False
        
        self._zoom = max(0.0, min(1.0, zoom))
        
        # Map 0-1 to PWM range (1000 = wide, 2000 = tele)
        zoom_pwm = SkydroidProtocol.PWM_MIN + int(self._zoom * (SkydroidProtocol.PWM_MAX - SkydroidProtocol.PWM_MIN))
        self._channels[SkydroidProtocol.CH_ZOOM] = zoom_pwm
        
        return await self._send_channels()
    
    async def point_at_target(self, target_x: float, target_y: float) -> bool:
        """
        Point gimbal at a target position (ROI).
        
        Calculates required pan/tilt to aim at target relative to cart position.
        
        Args:
            target_x: Target X position (North, meters from origin)
            target_y: Target Y position (East, meters from origin)
            
        Returns:
            True if command sent
        """
        import math
        
        # Get current position
        pos = self.get_local_position()
        current_x, current_y, current_yaw = pos
        
        # Calculate bearing to target
        dx = target_x - current_x
        dy = target_y - current_y
        distance = math.sqrt(dx*dx + dy*dy)
        
        if distance < 0.1:
            # Too close, can't calculate meaningful bearing
            return True
        
        target_bearing = math.atan2(dy, dx)
        
        # Calculate required pan (relative to current heading)
        pan_rad = target_bearing - current_yaw
        
        # Normalize to -pi..pi
        while pan_rad > math.pi:
            pan_rad -= 2 * math.pi
        while pan_rad < -math.pi:
            pan_rad += 2 * math.pi
        
        # Convert to normalized value (-1 to 1, assuming +/- 90 degree range)
        pan_normalized = pan_rad / (math.pi / 2)
        pan_normalized = max(-1.0, min(1.0, pan_normalized))
        
        # Tilt calculation would require knowing target height
        # For ground targets, keep tilt at 0 (level)
        tilt_normalized = 0.0
        
        return await self.set_gimbal(pan_normalized, tilt_normalized)
    
    async def _send_channels(self) -> bool:
        """
        Send current channel values to Skydroid.
        
        Returns:
            True if sent successfully
        """
        if not self._socket:
            return False
        
        try:
            packet = SkydroidProtocol.build_channel_packet(self._channels)
            self._socket.sendto(packet, (self.ip_address, self.command_port))
            return True
        except Exception as e:
            logger.error(f"Failed to send channels: {e}")
            return False

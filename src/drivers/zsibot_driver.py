"""
Zsibot SDI Protocol Driver

Implements the Zsibot quadruped robot communication protocol.
Maps VirtualVehicle interface to Zsibot hex packet commands.

Protocol Assumptions (see ASSUMPTIONS.md):
- UDP communication on port 5000 (command) and 5001 (telemetry)
- Packet format: [0x55 0xAA] [CMD] [LEN] [PAYLOAD...] [CHECKSUM]
- Velocity values are signed 16-bit integers in mm/s
"""

import asyncio
import struct
import logging
from typing import Optional, Tuple
import socket

from ..core.virtual_vehicle import VirtualVehicle, VehicleState, VelocityCommand


logger = logging.getLogger(__name__)


class ZsibotProtocol:
    """Zsibot SDI packet protocol definitions."""
    
    # Packet header
    HEADER = bytes([0x55, 0xAA])
    
    # Command types
    CMD_VELOCITY = 0x03
    CMD_STOP = 0x04
    CMD_STATUS_REQUEST = 0x10
    CMD_TELEMETRY = 0x20
    
    # Value limits (mm/s for velocity, degrees for yaw)
    MAX_VELOCITY_MM = 1000  # 1 m/s
    MAX_YAW_RATE_DEG = 180  # degrees per second
    
    @staticmethod
    def calculate_checksum(data: bytes) -> int:
        """
        Calculate XOR checksum for packet data.
        
        Args:
            data: Bytes after header
            
        Returns:
            XOR checksum byte
        """
        checksum = 0
        for byte in data:
            checksum ^= byte
        return checksum
    
    @classmethod
    def build_velocity_packet(
        cls,
        vx_ms: float,
        vy_ms: float,
        yaw_rate_rads: float
    ) -> bytes:
        """
        Build velocity command packet.
        
        Args:
            vx_ms: Forward velocity in m/s
            vy_ms: Lateral velocity in m/s
            yaw_rate_rads: Yaw rate in rad/s
            
        Returns:
            Complete packet bytes
        """
        import math
        
        # Convert to protocol units
        vx_mm = int(vx_ms * 1000)  # m/s -> mm/s
        vy_mm = int(vy_ms * 1000)
        yaw_deg = int(math.degrees(yaw_rate_rads))  # rad/s -> deg/s
        
        # Clamp values
        vx_mm = max(-cls.MAX_VELOCITY_MM, min(cls.MAX_VELOCITY_MM, vx_mm))
        vy_mm = max(-cls.MAX_VELOCITY_MM, min(cls.MAX_VELOCITY_MM, vy_mm))
        yaw_deg = max(-cls.MAX_YAW_RATE_DEG, min(cls.MAX_YAW_RATE_DEG, yaw_deg))
        
        # Build payload: 3 x signed 16-bit big-endian
        payload = struct.pack('>hhh', vx_mm, vy_mm, yaw_deg)
        
        # Build packet
        cmd = cls.CMD_VELOCITY
        length = len(payload)
        packet_data = bytes([cmd, length]) + payload
        checksum = cls.calculate_checksum(packet_data)
        
        return cls.HEADER + packet_data + bytes([checksum])
    
    @classmethod
    def build_stop_packet(cls) -> bytes:
        """Build emergency stop packet."""
        return cls.build_velocity_packet(0.0, 0.0, 0.0)
    
    @classmethod
    def build_status_request(cls) -> bytes:
        """Build telemetry request packet."""
        packet_data = bytes([cls.CMD_STATUS_REQUEST, 0])
        checksum = cls.calculate_checksum(packet_data)
        return cls.HEADER + packet_data + bytes([checksum])
    
    @classmethod
    def parse_telemetry(cls, data: bytes) -> Optional[dict]:
        """
        Parse telemetry response packet.
        
        Args:
            data: Raw packet bytes
            
        Returns:
            Dict with telemetry values, or None if invalid
        """
        if len(data) < 4:
            return None
        
        # Verify header
        if data[0:2] != cls.HEADER:
            return None
        
        cmd = data[2]
        length = data[3]
        
        if cmd != cls.CMD_TELEMETRY:
            return None
        
        if len(data) < 4 + length + 1:
            return None
        
        payload = data[4:4+length]
        checksum = data[4+length]
        
        # Verify checksum
        expected = cls.calculate_checksum(data[2:4+length])
        if checksum != expected:
            logger.warning(f"Telemetry checksum mismatch: {checksum} != {expected}")
            return None
        
        # Parse telemetry payload (assumed format)
        # [BATTERY] [GPS_LAT x4] [GPS_LON x4] [HEADING x2] [VX x2] [VY x2]
        if length >= 16:
            try:
                battery = payload[0]
                lat = struct.unpack('>i', payload[1:5])[0] / 1e7  # degrees
                lon = struct.unpack('>i', payload[5:9])[0] / 1e7
                heading = struct.unpack('>h', payload[9:11])[0] / 100.0  # degrees
                vx = struct.unpack('>h', payload[11:13])[0] / 1000.0  # m/s
                vy = struct.unpack('>h', payload[13:15])[0] / 1000.0
                
                return {
                    'battery_percent': battery,
                    'latitude': lat,
                    'longitude': lon,
                    'heading': heading,
                    'vx': vx,
                    'vy': vy,
                }
            except struct.error as e:
                logger.error(f"Failed to parse telemetry: {e}")
                return None
        
        return None


class ZsibotDriver(VirtualVehicle):
    """
    Zsibot quadruped robot driver.
    
    Communicates with Zsibot hardware using the SDI protocol over UDP.
    """
    
    def __init__(
        self,
        system_id: int,
        ip_address: str,
        name: str = "Zsibot Dog",
        command_port: int = 5000,
        telemetry_port: int = 5001,
        max_velocity: float = 1.0,
        max_yaw_rate: float = 0.785,
    ):
        """
        Initialize Zsibot driver.
        
        Args:
            system_id: MAVLink system ID
            ip_address: Robot IP address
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
        
        # UDP sockets
        self._cmd_socket: Optional[socket.socket] = None
        self._telem_socket: Optional[socket.socket] = None
        
        # Async transport
        self._cmd_transport = None
        self._telem_transport = None
        self._telem_protocol = None
        
        # Telemetry receive buffer
        self._last_telemetry: Optional[dict] = None
    
    async def connect(self) -> bool:
        """
        Establish UDP connection to Zsibot.
        
        Returns:
            True if connection established
        """
        try:
            loop = asyncio.get_event_loop()
            
            # Create command socket (send only)
            self._cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._cmd_socket.setblocking(False)
            
            # Create telemetry receiver
            self._telem_transport, self._telem_protocol = await loop.create_datagram_endpoint(
                lambda: ZsibotTelemetryProtocol(self),
                local_addr=('0.0.0.0', self.telemetry_port + self.system_id)  # Unique port per dog
            )
            
            self._connected = True
            logger.info(f"Connected to Zsibot at {self.ip_address}:{self.command_port}")
            
            # Send initial status request
            await self.request_telemetry()
            
            return True
            
        except Exception as e:
            logger.error(f"Failed to connect to Zsibot: {e}")
            return False
    
    async def disconnect(self) -> None:
        """Close connection to Zsibot."""
        if self._cmd_socket:
            self._cmd_socket.close()
            self._cmd_socket = None
        
        if self._telem_transport:
            self._telem_transport.close()
            self._telem_transport = None
        
        self._connected = False
        logger.info(f"Disconnected from Zsibot at {self.ip_address}")
    
    async def send_velocity(self, cmd: VelocityCommand) -> bool:
        """
        Send velocity command to Zsibot.
        
        Args:
            cmd: Velocity command (vx, vy, yaw_rate)
            
        Returns:
            True if command sent
        """
        if not self._cmd_socket:
            logger.warning("Not connected to Zsibot")
            return False
        
        # Scale by max velocity
        vx = cmd.vx
        vy = cmd.vy
        yaw_rate = cmd.yaw_rate
        
        # Build and send packet
        packet = ZsibotProtocol.build_velocity_packet(vx, vy, yaw_rate)
        
        try:
            self._cmd_socket.sendto(packet, (self.ip_address, self.command_port))
            
            # Update state with commanded velocity
            self.update_state(
                vx=vx,
                vy=vy,
                yaw_rate=yaw_rate,
            )
            self.state.last_command = asyncio.get_event_loop().time()
            
            return True
            
        except Exception as e:
            logger.error(f"Failed to send velocity to Zsibot: {e}")
            return False
    
    async def send_stop(self) -> bool:
        """
        Send immediate stop command to Zsibot.
        
        Returns:
            True if stop command sent
        """
        if not self._cmd_socket:
            return False
        
        packet = ZsibotProtocol.build_stop_packet()
        
        try:
            # Send multiple times for reliability
            for _ in range(3):
                self._cmd_socket.sendto(packet, (self.ip_address, self.command_port))
            
            self.update_state(vx=0.0, vy=0.0, yaw_rate=0.0)
            logger.info(f"Stop command sent to Zsibot {self.system_id}")
            return True
            
        except Exception as e:
            logger.error(f"Failed to send stop to Zsibot: {e}")
            return False
    
    async def request_telemetry(self) -> Optional[VehicleState]:
        """
        Request telemetry from Zsibot.
        
        Returns:
            Updated vehicle state
        """
        if not self._cmd_socket:
            return None
        
        packet = ZsibotProtocol.build_status_request()
        
        try:
            self._cmd_socket.sendto(packet, (self.ip_address, self.command_port))
            
            # Wait briefly for response
            await asyncio.sleep(0.05)
            
            # Return current state (may be updated by telemetry callback)
            return self.get_state()
            
        except Exception as e:
            logger.error(f"Failed to request telemetry: {e}")
            return None
    
    def handle_telemetry(self, data: bytes) -> None:
        """
        Handle incoming telemetry packet.
        
        Args:
            data: Raw packet data
        """
        import math
        
        parsed = ZsibotProtocol.parse_telemetry(data)
        if parsed:
            self._last_telemetry = parsed
            
            # Update state
            self.update_state(
                latitude=parsed.get('latitude', self.state.latitude),
                longitude=parsed.get('longitude', self.state.longitude),
                yaw=math.radians(parsed.get('heading', 0)),
                vx=parsed.get('vx', 0),
                vy=parsed.get('vy', 0),
                battery_percent=parsed.get('battery_percent', 0),
                gps_fix=3 if parsed.get('latitude', 0) != 0 else 0,
            )
            
            self.heartbeat_received()


class ZsibotTelemetryProtocol(asyncio.DatagramProtocol):
    """Async UDP protocol for receiving Zsibot telemetry."""
    
    def __init__(self, driver: ZsibotDriver):
        self.driver = driver
    
    def datagram_received(self, data: bytes, addr: Tuple[str, int]) -> None:
        """Handle incoming datagram."""
        self.driver.handle_telemetry(data)
    
    def error_received(self, exc: Exception) -> None:
        """Handle socket error."""
        logger.error(f"Telemetry socket error: {exc}")

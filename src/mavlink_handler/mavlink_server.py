"""
MAVLink UDP Server

Handles MAVLink communication with QGroundControl.
"""

import asyncio
import logging
import time
import socket
from typing import Optional, Callable, Dict, Any

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2


logger = logging.getLogger(__name__)


class MAVLinkServer:
    """
    MAVLink UDP server for communication with GCS.
    
    Features:
    - UDP listener for incoming MAVLink messages
    - Message dispatching to handlers
    - Heartbeat transmission
    - RTT measurement for latency monitoring
    """
    
    def __init__(
        self,
        listen_ip: str = "0.0.0.0",
        listen_port: int = 14550,
        system_id: int = 1,
        component_id: int = 1,
    ):
        """
        Initialize MAVLink server.
        
        Args:
            listen_ip: IP to listen on
            listen_port: UDP port
            system_id: Default system ID for outgoing messages
            component_id: Default component ID
        """
        self.listen_ip = listen_ip
        self.listen_port = listen_port
        self.system_id = system_id
        self.component_id = component_id
        
        # MAVLink connection
        self._mav: Optional[mavutil.mavfile] = None
        self._socket: Optional[socket.socket] = None
        
        # GCS address (learned from incoming messages)
        self._gcs_addr: Optional[tuple] = None
        
        # Message handlers
        self._handlers: Dict[str, Callable] = {}
        self._default_handler: Optional[Callable] = None
        
        # Heartbeat tracking
        self._last_heartbeat_sent: float = 0.0
        self._last_heartbeat_recv: float = 0.0
        self._heartbeat_rtt: float = 0.0
        
        # Running state
        self._running = False
        self._receive_task: Optional[asyncio.Task] = None
        self._heartbeat_task: Optional[asyncio.Task] = None
    
    async def start(self) -> bool:
        """
        Start the MAVLink server.
        
        Returns:
            True if started successfully
        """
        try:
            # Create UDP socket
            self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._socket.bind((self.listen_ip, self.listen_port))
            self._socket.setblocking(False)
            
            # Create MAVLink connection
            self._mav = mavutil.mavlink_connection(
                f'udpout:{self.listen_ip}:{self.listen_port}',
                source_system=self.system_id,
                source_component=self.component_id,
            )
            
            self._running = True
            
            # Start receive loop
            self._receive_task = asyncio.create_task(self._receive_loop())
            
            # Start heartbeat loop
            self._heartbeat_task = asyncio.create_task(self._heartbeat_loop())
            
            logger.info(f"MAVLink server started on {self.listen_ip}:{self.listen_port}")
            return True
            
        except Exception as e:
            logger.error(f"Failed to start MAVLink server: {e}")
            return False
    
    async def stop(self) -> None:
        """Stop the MAVLink server."""
        self._running = False
        
        if self._receive_task:
            self._receive_task.cancel()
            try:
                await self._receive_task
            except asyncio.CancelledError:
                pass
        
        if self._heartbeat_task:
            self._heartbeat_task.cancel()
            try:
                await self._heartbeat_task
            except asyncio.CancelledError:
                pass
        
        if self._socket:
            self._socket.close()
            self._socket = None
        
        logger.info("MAVLink server stopped")
    
    def register_handler(self, msg_type: str, handler: Callable) -> None:
        """
        Register a handler for a message type.
        
        Args:
            msg_type: MAVLink message type name (e.g., 'HEARTBEAT')
            handler: Async callback function(msg, addr)
        """
        self._handlers[msg_type] = handler
    
    def set_default_handler(self, handler: Callable) -> None:
        """Set default handler for unregistered message types."""
        self._default_handler = handler
    
    async def _receive_loop(self) -> None:
        """Receive and dispatch MAVLink messages."""
        loop = asyncio.get_event_loop()
        
        while self._running:
            try:
                # Receive data with timeout
                try:
                    data, addr = await asyncio.wait_for(
                        loop.sock_recvfrom(self._socket, 1024),
                        timeout=0.1
                    )
                except asyncio.TimeoutError:
                    continue
                
                # Remember GCS address
                if self._gcs_addr is None:
                    self._gcs_addr = addr
                    logger.info(f"GCS connected from {addr}")
                
                # Parse MAVLink messages
                for byte in data:
                    msg = self._mav.mav.parse_char(byte)
                    if msg:
                        await self._dispatch_message(msg, addr)
                
            except Exception as e:
                if self._running:
                    logger.error(f"Receive error: {e}")
                    await asyncio.sleep(0.1)
    
    async def _dispatch_message(self, msg: Any, addr: tuple) -> None:
        """Dispatch message to appropriate handler."""
        msg_type = msg.get_type()
        
        # Track heartbeat RTT
        if msg_type == 'HEARTBEAT':
            self._last_heartbeat_recv = time.time()
        
        # Find handler
        handler = self._handlers.get(msg_type, self._default_handler)
        
        if handler:
            try:
                if asyncio.iscoroutinefunction(handler):
                    await handler(msg, addr)
                else:
                    handler(msg, addr)
            except Exception as e:
                logger.error(f"Handler error for {msg_type}: {e}")
    
    async def _heartbeat_loop(self) -> None:
        """Send heartbeats at 1Hz."""
        while self._running:
            try:
                await self.send_heartbeat()
                await asyncio.sleep(1.0)
            except Exception as e:
                logger.error(f"Heartbeat error: {e}")
                await asyncio.sleep(1.0)
    
    async def send_heartbeat(
        self,
        vehicle_type: int = mavlink2.MAV_TYPE_GROUND_ROVER,
        autopilot: int = mavlink2.MAV_AUTOPILOT_GENERIC,
        base_mode: int = 0,
        custom_mode: int = 0,
        system_status: int = mavlink2.MAV_STATE_ACTIVE,
    ) -> None:
        """
        Send heartbeat message.
        
        Args:
            vehicle_type: MAV_TYPE
            autopilot: MAV_AUTOPILOT
            base_mode: MAV_MODE flags
            custom_mode: Custom mode value
            system_status: MAV_STATE
        """
        msg = self._mav.mav.heartbeat_encode(
            vehicle_type,
            autopilot,
            base_mode,
            custom_mode,
            system_status,
        )
        await self._send_message(msg)
        self._last_heartbeat_sent = time.time()
    
    async def send_message(self, msg: Any) -> bool:
        """
        Send a MAVLink message to GCS.
        
        Args:
            msg: MAVLink message object
            
        Returns:
            True if sent successfully
        """
        return await self._send_message(msg)
    
    async def _send_message(self, msg: Any) -> bool:
        """Internal message send."""
        if self._socket is None or self._gcs_addr is None:
            return False
        
        try:
            data = msg.pack(self._mav.mav)
            self._socket.sendto(data, self._gcs_addr)
            return True
        except Exception as e:
            logger.error(f"Send error: {e}")
            return False
    
    def send_message_sync(self, msg: Any) -> bool:
        """
        Send message synchronously (for use in non-async contexts).
        
        Args:
            msg: MAVLink message
            
        Returns:
            True if sent
        """
        if self._socket is None or self._gcs_addr is None:
            return False
        
        try:
            data = msg.pack(self._mav.mav)
            self._socket.sendto(data, self._gcs_addr)
            return True
        except Exception as e:
            logger.error(f"Sync send error: {e}")
            return False
    
    @property
    def mav(self) -> Optional[Any]:
        """Get MAVLink connection for creating messages."""
        return self._mav.mav if self._mav else None
    
    @property
    def gcs_connected(self) -> bool:
        """Check if GCS is connected (received heartbeat recently)."""
        return (time.time() - self._last_heartbeat_recv) < 5.0
    
    @property
    def heartbeat_rtt_ms(self) -> float:
        """Get estimated heartbeat RTT in milliseconds."""
        if self._last_heartbeat_recv > 0 and self._last_heartbeat_sent > 0:
            # This is a rough estimate
            return abs(self._last_heartbeat_recv - self._last_heartbeat_sent) * 1000
        return 0.0

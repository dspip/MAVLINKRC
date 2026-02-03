"""
Video Stream Controller

Controls RTSP stream selection and encoding parameters.
Only the focused vehicle's stream is active at any time.
"""

import asyncio
import logging
from dataclasses import dataclass
from typing import Dict, Optional, Callable, List
from enum import Enum


logger = logging.getLogger(__name__)


class VideoCodec(Enum):
    """Supported video codecs."""
    H264 = "h264"
    H265 = "h265"


class StreamQuality(Enum):
    """Stream quality presets."""
    HIGH = "high"       # Full resolution, high bitrate
    MEDIUM = "medium"   # Reduced bitrate
    LOW = "low"         # Lowest quality for poor connections


@dataclass
class StreamConfig:
    """Configuration for a video stream."""
    url: str
    codec: VideoCodec = VideoCodec.H264
    quality: StreamQuality = StreamQuality.HIGH
    active: bool = False


@dataclass
class VehicleStreamInfo:
    """Stream information for a vehicle."""
    system_id: int
    rtsp_url: str
    codec: VideoCodec = VideoCodec.H264
    quality: StreamQuality = StreamQuality.HIGH


class StreamController:
    """
    Controls video stream selection and parameters.
    
    Features:
    - Focus-linked video: only active vehicle streams
    - Codec switching (H.264/H.265)
    - Quality/bitrate management based on latency
    
    Note: This controller manages stream selection and parameters,
    but does not handle actual video decoding/display (out of scope).
    """
    
    def __init__(self, rtsp_port: int = 554):
        """
        Initialize stream controller.
        
        Args:
            rtsp_port: Default RTSP port
        """
        self.rtsp_port = rtsp_port
        
        # Registered streams per vehicle
        self._streams: Dict[int, VehicleStreamInfo] = {}
        
        # Currently active stream
        self._active_stream: Optional[int] = None
        
        # Quality management
        self._current_quality = StreamQuality.HIGH
        
        # Callbacks
        self._on_stream_changed: List[Callable[[Optional[int], Optional[str]], None]] = []
        self._on_quality_changed: List[Callable[[StreamQuality], None]] = []
    
    def register_stream(
        self,
        system_id: int,
        ip_address: str,
        port: Optional[int] = None,
        path: str = "/live",
        codec: VideoCodec = VideoCodec.H264,
    ) -> None:
        """
        Register a video stream for a vehicle.
        
        Args:
            system_id: Vehicle system ID
            ip_address: Camera/vehicle IP
            port: RTSP port (default: 554)
            path: RTSP path
            codec: Video codec
        """
        port = port or self.rtsp_port
        url = f"rtsp://{ip_address}:{port}{path}"
        
        self._streams[system_id] = VehicleStreamInfo(
            system_id=system_id,
            rtsp_url=url,
            codec=codec,
        )
        
        logger.info(f"Registered stream for vehicle {system_id}: {url}")
    
    def unregister_stream(self, system_id: int) -> None:
        """Remove stream registration."""
        if system_id in self._streams:
            # Stop if active
            if self._active_stream == system_id:
                self._active_stream = None
            
            del self._streams[system_id]
            logger.info(f"Unregistered stream for vehicle {system_id}")
    
    async def set_active_vehicle(self, system_id: Optional[int]) -> Optional[str]:
        """
        Set the active vehicle for streaming.
        
        Only one vehicle streams at a time (focus-linked).
        
        Args:
            system_id: Vehicle to activate, or None to stop all
            
        Returns:
            RTSP URL of active stream, or None
        """
        old_active = self._active_stream
        
        if system_id is None:
            # Stop all streaming
            self._active_stream = None
            url = None
        elif system_id in self._streams:
            self._active_stream = system_id
            url = self._streams[system_id].rtsp_url
        else:
            logger.warning(f"No stream registered for vehicle {system_id}")
            return None
        
        # Notify if changed
        if old_active != self._active_stream:
            logger.info(f"Active stream changed: {old_active} -> {self._active_stream}")
            self._notify_stream_changed(self._active_stream, url)
        
        return url
    
    def get_active_url(self) -> Optional[str]:
        """Get URL of currently active stream."""
        if self._active_stream and self._active_stream in self._streams:
            return self._streams[self._active_stream].rtsp_url
        return None
    
    def get_stream_info(self, system_id: int) -> Optional[VehicleStreamInfo]:
        """Get stream info for a vehicle."""
        return self._streams.get(system_id)
    
    async def set_quality(self, quality: StreamQuality) -> None:
        """
        Set stream quality level.
        
        Args:
            quality: Quality preset
        """
        if quality != self._current_quality:
            self._current_quality = quality
            
            logger.info(f"Stream quality set to: {quality.value}")
            
            # Notify callbacks
            for callback in self._on_quality_changed:
                try:
                    callback(quality)
                except Exception as e:
                    logger.error(f"Quality callback error: {e}")
    
    async def set_codec(self, system_id: int, codec: VideoCodec) -> bool:
        """
        Set codec for a vehicle's stream.
        
        Args:
            system_id: Vehicle ID
            codec: Desired codec
            
        Returns:
            True if codec changed
        """
        if system_id in self._streams:
            self._streams[system_id].codec = codec
            logger.info(f"Vehicle {system_id} codec set to: {codec.value}")
            return True
        return False
    
    async def handle_latency_warning(self, rtt_ms: float) -> None:
        """
        Handle latency warning - reduce quality.
        
        Called by latency monitor when RTT exceeds warning threshold.
        
        Args:
            rtt_ms: Current round-trip time
        """
        if self._current_quality == StreamQuality.HIGH:
            await self.set_quality(StreamQuality.MEDIUM)
            logger.info(f"Reduced stream quality due to latency: {rtt_ms:.1f}ms")
    
    async def handle_latency_critical(self, rtt_ms: float) -> None:
        """
        Handle critical latency - pause video or minimum quality.
        
        Called by latency monitor when RTT exceeds critical threshold.
        
        Args:
            rtt_ms: Current round-trip time
        """
        if self._current_quality != StreamQuality.LOW:
            await self.set_quality(StreamQuality.LOW)
            logger.warning(f"Minimum stream quality due to high latency: {rtt_ms:.1f}ms")
    
    def _notify_stream_changed(
        self,
        system_id: Optional[int],
        url: Optional[str]
    ) -> None:
        """Notify callbacks of stream change."""
        for callback in self._on_stream_changed:
            try:
                callback(system_id, url)
            except Exception as e:
                logger.error(f"Stream callback error: {e}")
    
    def on_stream_changed(
        self,
        callback: Callable[[Optional[int], Optional[str]], None]
    ) -> None:
        """
        Register callback for stream changes.
        
        Args:
            callback: Function(system_id, url)
        """
        self._on_stream_changed.append(callback)
    
    def on_quality_changed(self, callback: Callable[[StreamQuality], None]) -> None:
        """Register callback for quality changes."""
        self._on_quality_changed.append(callback)
    
    @property
    def active_stream_id(self) -> Optional[int]:
        """Get ID of vehicle with active stream."""
        return self._active_stream
    
    @property
    def current_quality(self) -> StreamQuality:
        """Get current quality setting."""
        return self._current_quality

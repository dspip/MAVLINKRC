"""
Watchdog Timer System

Monitors vehicle communication and triggers failsafe on timeout.
"""

import asyncio
import logging
import time
from typing import Dict, Optional, Callable, List

from ..core.vehicle_manager import VehicleManager
from ..core.virtual_vehicle import VirtualVehicle, VehicleMode


logger = logging.getLogger(__name__)


class Watchdog:
    """
    Watchdog timer for vehicle communication monitoring.
    
    Features:
    - Per-vehicle timeout monitoring
    - Automatic stop on command timeout
    - Latency monitoring with configurable thresholds
    """
    
    def __init__(
        self,
        vehicle_manager: VehicleManager,
        command_timeout_ms: int = 500,
        heartbeat_timeout_ms: int = 2000,
        check_interval_ms: int = 100,
    ):
        """
        Initialize watchdog.
        
        Args:
            vehicle_manager: Vehicle manager
            command_timeout_ms: Stop vehicle if no command for this long
            heartbeat_timeout_ms: Consider vehicle disconnected after this
            check_interval_ms: How often to check timeouts
        """
        self.vehicles = vehicle_manager
        self.command_timeout = command_timeout_ms / 1000.0
        self.heartbeat_timeout = heartbeat_timeout_ms / 1000.0
        self.check_interval = check_interval_ms / 1000.0
        
        # Per-vehicle tracking
        self._last_command: Dict[int, float] = {}
        self._last_heartbeat: Dict[int, float] = {}
        
        # Callbacks
        self._on_timeout: List[Callable[[int, str], None]] = []
        
        # Running state
        self._running = False
        self._task: Optional[asyncio.Task] = None
    
    async def start(self) -> None:
        """Start watchdog monitoring."""
        self._running = True
        
        # Initialize tracking for all vehicles
        now = time.time()
        for vehicle in self.vehicles.get_all_vehicles():
            self._last_command[vehicle.system_id] = now
            self._last_heartbeat[vehicle.system_id] = now
        
        self._task = asyncio.create_task(self._monitor_loop())
        logger.info("Watchdog started")
    
    async def stop(self) -> None:
        """Stop watchdog monitoring."""
        self._running = False
        
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
        
        logger.info("Watchdog stopped")
    
    def feed(self, system_id: int, feed_type: str = "command") -> None:
        """
        Feed the watchdog (reset timeout).
        
        Call this when a valid command is sent to a vehicle.
        
        Args:
            system_id: Vehicle system ID
            feed_type: Type of feed ("command" or "heartbeat")
        """
        now = time.time()
        
        if feed_type == "command":
            self._last_command[system_id] = now
        elif feed_type == "heartbeat":
            self._last_heartbeat[system_id] = now
    
    async def _monitor_loop(self) -> None:
        """Main monitoring loop."""
        while self._running:
            try:
                now = time.time()
                
                for vehicle in self.vehicles.get_all_vehicles():
                    await self._check_vehicle(vehicle, now)
                
                await asyncio.sleep(self.check_interval)
                
            except Exception as e:
                logger.error(f"Watchdog error: {e}")
                await asyncio.sleep(self.check_interval)
    
    async def _check_vehicle(self, vehicle: VirtualVehicle, now: float) -> None:
        """Check a single vehicle for timeouts."""
        system_id = vehicle.system_id
        
        # Skip if not armed or in emergency mode
        if not vehicle.state.armed or vehicle.state.mode == VehicleMode.EMERGENCY:
            return
        
        # Check command timeout (only in manual mode)
        if vehicle.state.mode == VehicleMode.MANUAL:
            last_cmd = self._last_command.get(system_id, now)
            if now - last_cmd > self.command_timeout:
                await self._handle_command_timeout(vehicle)
        
        # Check heartbeat timeout
        last_hb = self._last_heartbeat.get(system_id, now)
        if now - last_hb > self.heartbeat_timeout:
            await self._handle_heartbeat_timeout(vehicle)
    
    async def _handle_command_timeout(self, vehicle: VirtualVehicle) -> None:
        """Handle command timeout - stop vehicle."""
        logger.warning(f"Command timeout for vehicle {vehicle.system_id}")
        
        # Send stop
        await vehicle.send_stop()
        
        # Notify callbacks
        self._notify_timeout(vehicle.system_id, "command")
        
        # Reset timer to avoid repeated triggers
        self._last_command[vehicle.system_id] = time.time()
    
    async def _handle_heartbeat_timeout(self, vehicle: VirtualVehicle) -> None:
        """Handle heartbeat timeout - vehicle disconnected."""
        logger.warning(f"Heartbeat timeout for vehicle {vehicle.system_id}")
        
        # Stop and set to hold
        await vehicle.send_stop()
        vehicle.set_mode(VehicleMode.HOLD)
        
        # Notify callbacks
        self._notify_timeout(vehicle.system_id, "heartbeat")
        
        # Reset timer
        self._last_heartbeat[vehicle.system_id] = time.time()
    
    def _notify_timeout(self, system_id: int, timeout_type: str) -> None:
        """Notify callbacks of timeout."""
        for callback in self._on_timeout:
            try:
                callback(system_id, timeout_type)
            except Exception as e:
                logger.error(f"Timeout callback error: {e}")
    
    def on_timeout(self, callback: Callable[[int, str], None]) -> None:
        """
        Register callback for timeout events.
        
        Args:
            callback: Function(system_id, timeout_type)
        """
        self._on_timeout.append(callback)


class LatencyMonitor:
    """
    Monitors communication latency and triggers bandwidth management.
    """
    
    def __init__(
        self,
        warning_threshold_ms: int = 100,
        critical_threshold_ms: int = 200,
    ):
        """
        Initialize latency monitor.
        
        Args:
            warning_threshold_ms: Trigger warning above this
            critical_threshold_ms: Trigger critical action above this
        """
        self.warning_threshold = warning_threshold_ms
        self.critical_threshold = critical_threshold_ms
        
        # RTT tracking
        self._rtt_samples: List[float] = []
        self._max_samples = 10
        
        # Callbacks
        self._on_warning: List[Callable[[float], None]] = []
        self._on_critical: List[Callable[[float], None]] = []
        
        # State
        self._in_warning = False
        self._in_critical = False
    
    def record_rtt(self, rtt_ms: float) -> None:
        """
        Record an RTT measurement.
        
        Args:
            rtt_ms: Round-trip time in milliseconds
        """
        self._rtt_samples.append(rtt_ms)
        
        # Keep only recent samples
        if len(self._rtt_samples) > self._max_samples:
            self._rtt_samples.pop(0)
        
        # Check thresholds
        avg_rtt = self.average_rtt
        
        if avg_rtt > self.critical_threshold:
            if not self._in_critical:
                self._in_critical = True
                self._notify_critical(avg_rtt)
        elif avg_rtt > self.warning_threshold:
            self._in_critical = False
            if not self._in_warning:
                self._in_warning = True
                self._notify_warning(avg_rtt)
        else:
            self._in_warning = False
            self._in_critical = False
    
    @property
    def average_rtt(self) -> float:
        """Get average RTT from recent samples."""
        if not self._rtt_samples:
            return 0.0
        return sum(self._rtt_samples) / len(self._rtt_samples)
    
    def _notify_warning(self, rtt: float) -> None:
        """Notify warning callbacks."""
        logger.warning(f"Latency warning: {rtt:.1f}ms")
        for callback in self._on_warning:
            try:
                callback(rtt)
            except Exception as e:
                logger.error(f"Latency callback error: {e}")
    
    def _notify_critical(self, rtt: float) -> None:
        """Notify critical callbacks."""
        logger.error(f"Latency critical: {rtt:.1f}ms")
        for callback in self._on_critical:
            try:
                callback(rtt)
            except Exception as e:
                logger.error(f"Latency callback error: {e}")
    
    def on_warning(self, callback: Callable[[float], None]) -> None:
        """Register callback for warning threshold."""
        self._on_warning.append(callback)
    
    def on_critical(self, callback: Callable[[float], None]) -> None:
        """Register callback for critical threshold."""
        self._on_critical.append(callback)

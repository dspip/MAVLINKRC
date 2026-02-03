"""
Mission Executor

Executes MAVLink waypoint missions using the PID navigation engine.
Handles mission state machine and waypoint sequencing.
"""

import asyncio
import logging
import time
from dataclasses import dataclass, field
from enum import IntEnum, auto
from typing import List, Optional, Callable

from .pid_controller import PositionController
from .coordinate_transform import CoordinateTransform, RTSOrigin
from ..core.virtual_vehicle import VirtualVehicle, VelocityCommand, VehicleMode


logger = logging.getLogger(__name__)


class MissionState(IntEnum):
    """Mission execution state."""
    IDLE = 0
    LOADED = auto()      # Mission loaded, not started
    RUNNING = auto()     # Actively executing
    PAUSED = auto()      # Paused at current waypoint
    COMPLETED = auto()   # All waypoints reached
    ABORTED = auto()     # Mission aborted


@dataclass
class Waypoint:
    """Mission waypoint."""
    seq: int = 0                # Sequence number
    x: float = 0.0              # North offset from origin (meters)
    y: float = 0.0              # East offset from origin (meters)
    z: float = 0.0              # Down offset (meters, usually 0 for ground)
    hold_time: float = 0.0      # Time to hold at waypoint (seconds)
    acceptance_radius: float = 1.0  # Radius to consider reached (meters)
    
    # Original MAVLink data (for reference)
    command: int = 16           # MAV_CMD (16 = NAV_WAYPOINT)
    frame: int = 0              # MAV_FRAME
    autocontinue: bool = True


@dataclass
class Mission:
    """Complete mission definition."""
    waypoints: List[Waypoint] = field(default_factory=list)
    current_index: int = 0
    state: MissionState = MissionState.IDLE
    
    # Timestamps
    start_time: float = 0.0
    end_time: float = 0.0
    
    def add_waypoint(self, wp: Waypoint) -> None:
        """Add waypoint to mission."""
        wp.seq = len(self.waypoints)
        self.waypoints.append(wp)
    
    def get_current(self) -> Optional[Waypoint]:
        """Get current waypoint."""
        if 0 <= self.current_index < len(self.waypoints):
            return self.waypoints[self.current_index]
        return None
    
    def advance(self) -> bool:
        """
        Advance to next waypoint.
        
        Returns:
            True if advanced, False if mission complete
        """
        self.current_index += 1
        if self.current_index >= len(self.waypoints):
            self.state = MissionState.COMPLETED
            self.end_time = time.time()
            return False
        return True
    
    def reset(self) -> None:
        """Reset mission to beginning."""
        self.current_index = 0
        self.state = MissionState.LOADED
        self.start_time = 0.0
        self.end_time = 0.0


class MissionExecutor:
    """
    Executes waypoint missions on a virtual vehicle.
    
    Features:
    - 10Hz control loop
    - PID-based navigation
    - Waypoint sequencing
    - Hold time support
    - Mission state machine
    """
    
    def __init__(
        self,
        vehicle: VirtualVehicle,
        controller: Optional[PositionController] = None,
        loop_rate_hz: float = 10.0,
    ):
        """
        Initialize mission executor.
        
        Args:
            vehicle: Target vehicle
            controller: Position controller (created if None)
            loop_rate_hz: Control loop rate
        """
        self.vehicle = vehicle
        self.controller = controller or PositionController(
            max_velocity=vehicle.max_velocity,
            max_yaw_rate=vehicle.max_yaw_rate,
        )
        self.loop_rate_hz = loop_rate_hz
        self.loop_period = 1.0 / loop_rate_hz
        
        # Coordinate transform (set when origin captured)
        self.transform = CoordinateTransform()
        
        # Current mission
        self.mission: Optional[Mission] = None
        
        # Control loop task
        self._control_task: Optional[asyncio.Task] = None
        self._running = False
        
        # Waypoint hold tracking
        self._hold_start_time: float = 0.0
        
        # Callbacks
        self._on_waypoint_reached: List[Callable[[int], None]] = []
        self._on_mission_complete: List[Callable[[], None]] = []
    
    def set_origin(self, origin: RTSOrigin) -> None:
        """
        Set RTS origin for coordinate transformation.
        
        Args:
            origin: Origin captured at ARM time
        """
        self.transform.set_origin(origin)
        logger.info(f"Mission origin set: ({origin.latitude:.6f}, {origin.longitude:.6f})")
    
    def load_mission(self, waypoints: List[Waypoint]) -> bool:
        """
        Load a mission from waypoint list.
        
        Args:
            waypoints: List of waypoints
            
        Returns:
            True if loaded successfully
        """
        if not waypoints:
            logger.warning("Cannot load empty mission")
            return False
        
        self.mission = Mission(waypoints=waypoints)
        self.mission.state = MissionState.LOADED
        
        logger.info(f"Mission loaded with {len(waypoints)} waypoints")
        return True
    
    def load_mission_from_mavlink(self, items: list) -> bool:
        """
        Load mission from MAVLink MISSION_ITEM_INT messages.
        
        Args:
            items: List of MAVLink mission items
            
        Returns:
            True if loaded successfully
        """
        if self.transform.origin is None:
            logger.error("Cannot load mission: origin not set")
            return False
        
        waypoints = []
        for item in items:
            # Convert MAVLink coordinates to local NED
            x, y, z = self.transform.mavlink_to_local(
                item.get('x', 0),
                item.get('y', 0),
                item.get('z', 0) * 1000  # Assuming z is in meters, convert to mm
            )
            
            wp = Waypoint(
                seq=item.get('seq', len(waypoints)),
                x=x,
                y=y,
                z=z,
                command=item.get('command', 16),
                frame=item.get('frame', 0),
                autocontinue=item.get('autocontinue', 1) == 1,
                hold_time=item.get('param1', 0),
                acceptance_radius=item.get('param2', 1.0),
            )
            waypoints.append(wp)
        
        return self.load_mission(waypoints)
    
    async def start(self) -> bool:
        """
        Start mission execution.
        
        Returns:
            True if started successfully
        """
        if self.mission is None or self.mission.state == MissionState.IDLE:
            logger.warning("No mission loaded")
            return False
        
        if not self.vehicle.state.armed:
            logger.warning("Vehicle not armed")
            return False
        
        # Set vehicle mode
        self.vehicle.set_mode(VehicleMode.MISSION)
        
        # Start mission
        self.mission.state = MissionState.RUNNING
        self.mission.start_time = time.time()
        
        # Set first waypoint target
        wp = self.mission.get_current()
        if wp:
            self.controller.set_target(wp.x, wp.y)
        
        # Start control loop
        self._running = True
        self._control_task = asyncio.create_task(self._control_loop())
        
        logger.info("Mission started")
        return True
    
    async def pause(self) -> None:
        """Pause mission execution."""
        if self.mission and self.mission.state == MissionState.RUNNING:
            self.mission.state = MissionState.PAUSED
            
            # Send stop command
            await self.vehicle.send_stop()
            
            logger.info("Mission paused")
    
    async def resume(self) -> None:
        """Resume paused mission."""
        if self.mission and self.mission.state == MissionState.PAUSED:
            self.mission.state = MissionState.RUNNING
            logger.info("Mission resumed")
    
    async def abort(self) -> None:
        """Abort mission and stop vehicle."""
        if self.mission:
            self.mission.state = MissionState.ABORTED
        
        self._running = False
        
        # Stop control loop
        if self._control_task:
            self._control_task.cancel()
            try:
                await self._control_task
            except asyncio.CancelledError:
                pass
            self._control_task = None
        
        # Stop vehicle
        await self.vehicle.send_stop()
        self.vehicle.set_mode(VehicleMode.HOLD)
        
        logger.info("Mission aborted")
    
    async def _control_loop(self) -> None:
        """Main control loop running at configured rate."""
        logger.info(f"Control loop started at {self.loop_rate_hz} Hz")
        
        while self._running:
            loop_start = time.time()
            
            try:
                await self._control_iteration()
            except Exception as e:
                logger.error(f"Control loop error: {e}")
            
            # Maintain loop rate
            elapsed = time.time() - loop_start
            sleep_time = self.loop_period - elapsed
            if sleep_time > 0:
                await asyncio.sleep(sleep_time)
            else:
                logger.warning(f"Control loop overrun: {elapsed*1000:.1f}ms")
        
        logger.info("Control loop stopped")
    
    async def _control_iteration(self) -> None:
        """Single iteration of control loop."""
        if not self.mission or self.mission.state != MissionState.RUNNING:
            return
        
        # Get current position
        x, y, yaw = self.vehicle.get_local_position()
        
        # Get current waypoint
        wp = self.mission.get_current()
        if wp is None:
            return
        
        # Update controller
        vx, vy, yaw_rate, reached = self.controller.update(x, y, yaw)
        
        # Check if waypoint reached
        if reached:
            await self._handle_waypoint_reached(wp)
        else:
            # Send velocity command
            cmd = VelocityCommand(vx=vx, vy=vy, yaw_rate=yaw_rate)
            await self.vehicle.send_velocity(cmd)
    
    async def _handle_waypoint_reached(self, wp: Waypoint) -> None:
        """Handle reaching a waypoint."""
        # Check hold time
        if wp.hold_time > 0:
            if self._hold_start_time == 0:
                # Start hold timer
                self._hold_start_time = time.time()
                logger.info(f"Waypoint {wp.seq} reached, holding for {wp.hold_time}s")
                
                # Stop at waypoint
                await self.vehicle.send_stop()
                return
            
            # Check if hold complete
            if time.time() - self._hold_start_time < wp.hold_time:
                return
        
        # Reset hold timer
        self._hold_start_time = 0
        
        logger.info(f"Waypoint {wp.seq} complete")
        
        # Notify callbacks
        for callback in self._on_waypoint_reached:
            try:
                callback(wp.seq)
            except Exception as e:
                logger.error(f"Waypoint callback error: {e}")
        
        # Advance to next waypoint
        if self.mission.advance():
            next_wp = self.mission.get_current()
            if next_wp:
                self.controller.set_target(next_wp.x, next_wp.y)
                logger.info(f"Advancing to waypoint {next_wp.seq}")
        else:
            # Mission complete
            await self._handle_mission_complete()
    
    async def _handle_mission_complete(self) -> None:
        """Handle mission completion."""
        logger.info("Mission complete!")
        
        # Stop vehicle
        await self.vehicle.send_stop()
        self.vehicle.set_mode(VehicleMode.HOLD)
        
        # Stop control loop
        self._running = False
        
        # Notify callbacks
        for callback in self._on_mission_complete:
            try:
                callback()
            except Exception as e:
                logger.error(f"Mission complete callback error: {e}")
    
    # Event registration
    def on_waypoint_reached(self, callback: Callable[[int], None]) -> None:
        """Register callback for waypoint reached events."""
        self._on_waypoint_reached.append(callback)
    
    def on_mission_complete(self, callback: Callable[[], None]) -> None:
        """Register callback for mission complete event."""
        self._on_mission_complete.append(callback)
    
    @property
    def state(self) -> MissionState:
        """Get current mission state."""
        if self.mission:
            return self.mission.state
        return MissionState.IDLE
    
    @property
    def current_waypoint(self) -> Optional[Waypoint]:
        """Get current target waypoint."""
        if self.mission:
            return self.mission.get_current()
        return None
    
    @property
    def progress(self) -> tuple:
        """
        Get mission progress.
        
        Returns:
            (current_index, total_waypoints)
        """
        if self.mission:
            return (self.mission.current_index, len(self.mission.waypoints))
        return (0, 0)

"""
Chaquopy Bridge Interface

This module provides the entry points called from Kotlin/Android.
All public functions here are callable from the Android layer via Chaquopy.

Usage from Kotlin:
    val py = Python.getInstance()
    val bridge = py.getModule("mavlink2rc.bridge")
    bridge.callAttr("initialize", configYaml)
    bridge.callAttr("start")
"""

import asyncio
import threading
import logging
from typing import Optional, Callable, Dict, Any, List

from .core.config import Config
from .core.vehicle_manager import VehicleManager
from .core.virtual_vehicle import VehicleState, VehicleMode, VelocityCommand
from .drivers.zsibot_driver import ZsibotDriver
from .drivers.skydroid_driver import SkydroidDriver
from .mavlink_handler.mavlink_server import MAVLinkServer
from .mavlink_handler.message_handler import MessageHandler
from .mavlink_handler.telemetry_publisher import TelemetryPublisher
from .navigation.pid_controller import JoystickProcessor
from .navigation.mission_executor import MissionExecutor
from .navigation.coordinate_transform import RTSOrigin
from .safety.estop import EmergencyStop
from .safety.watchdog import Watchdog, LatencyMonitor
from .video.stream_controller import StreamController


logger = logging.getLogger(__name__)


class MAVLINK2RCBridge:
    """
    Bridge class for Chaquopy integration.
    
    Kotlin code interacts with this class to control the middleware.
    This class manages the asyncio event loop in a background thread,
    allowing the Android main thread to remain responsive.
    """
    
    _instance: Optional['MAVLINK2RCBridge'] = None
    
    def __init__(self):
        # Configuration
        self._config: Optional[Config] = None
        
        # Core components
        self._vehicle_manager: Optional[VehicleManager] = None
        self._mavlink_server: Optional[MAVLinkServer] = None
        self._message_handler: Optional[MessageHandler] = None
        self._telemetry_publisher: Optional[TelemetryPublisher] = None
        
        # Safety components
        self._estop: Optional[EmergencyStop] = None
        self._watchdog: Optional[Watchdog] = None
        self._latency_monitor: Optional[LatencyMonitor] = None
        
        # Navigation
        self._joystick = JoystickProcessor(deadzone=0.05)
        self._mission_executors: Dict[int, MissionExecutor] = {}
        
        # Video
        self._stream_controller: Optional[StreamController] = None
        
        # Async management
        self._running = False
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        
        # Callbacks to Kotlin (set via registration methods)
        self._on_vehicle_state_changed: Optional[Callable[[int, Dict], None]] = None
        self._on_connection_changed: Optional[Callable[[int, bool], None]] = None
        self._on_mode_changed: Optional[Callable[[int, str], None]] = None
        self._on_error: Optional[Callable[[str], None]] = None
        self._on_estop_activated: Optional[Callable[[], None]] = None
    
    @classmethod
    def get_instance(cls) -> 'MAVLINK2RCBridge':
        """Get singleton instance."""
        if cls._instance is None:
            cls._instance = cls()
        return cls._instance
    
    # ========================================================================
    # LIFECYCLE METHODS (Called from Kotlin)
    # ========================================================================
    
    def initialize(self, config_yaml: str) -> bool:
        """
        Initialize the middleware with YAML configuration.
        
        Args:
            config_yaml: YAML configuration string (from assets/config.yaml)
            
        Returns:
            True if initialization successful
        """
        try:
            import yaml
            config_dict = yaml.safe_load(config_yaml)
            self._config = Config.from_dict(config_dict)
            
            # Create vehicle manager
            self._vehicle_manager = VehicleManager()
            
            # Create vehicles from config
            for vehicle_cfg in self._config.vehicles:
                if vehicle_cfg.vehicle_type == "zsibot":
                    vehicle = ZsibotDriver(
                        system_id=vehicle_cfg.system_id,
                        ip_address=vehicle_cfg.ip_address,
                        name=vehicle_cfg.name,
                        command_port=vehicle_cfg.command_port,
                        telemetry_port=vehicle_cfg.telemetry_port,
                        max_velocity=vehicle_cfg.max_velocity,
                        max_yaw_rate=vehicle_cfg.max_yaw_rate,
                    )
                elif vehicle_cfg.vehicle_type == "skydroid":
                    vehicle = SkydroidDriver(
                        system_id=vehicle_cfg.system_id,
                        ip_address=vehicle_cfg.ip_address,
                        name=vehicle_cfg.name,
                        command_port=vehicle_cfg.command_port,
                        telemetry_port=vehicle_cfg.telemetry_port,
                        max_velocity=vehicle_cfg.max_velocity,
                        max_yaw_rate=vehicle_cfg.max_yaw_rate,
                    )
                else:
                    logger.warning(f"Unknown vehicle type: {vehicle_cfg.vehicle_type}")
                    continue
                
                self._vehicle_manager.register_vehicle(vehicle)
                logger.info(f"Registered vehicle: {vehicle}")
            
            # Create joystick processor with config
            self._joystick = JoystickProcessor(
                deadzone=self._config.joystick.deadzone,
                max_velocity=1.0,  # Will be scaled per-vehicle
                max_yaw_rate=0.785,
            )
            
            # Create safety systems
            self._estop = EmergencyStop(self._vehicle_manager)
            self._watchdog = Watchdog(
                vehicle_manager=self._vehicle_manager,
                command_timeout_ms=self._config.safety.watchdog_timeout_ms,
                heartbeat_timeout_ms=self._config.safety.heartbeat_timeout_ms,
            )
            self._latency_monitor = LatencyMonitor(
                warning_threshold_ms=self._config.safety.latency_warning_ms,
                critical_threshold_ms=self._config.safety.latency_critical_ms,
            )
            
            # Create stream controller
            self._stream_controller = StreamController(
                rtsp_port=self._config.video.rtsp_port
            )
            
            # Register video streams
            for vehicle_cfg in self._config.vehicles:
                self._stream_controller.register_stream(
                    system_id=vehicle_cfg.system_id,
                    ip_address=vehicle_cfg.ip_address,
                )
            
            logger.info("MAVLINK2RC initialized successfully")
            return True
            
        except Exception as e:
            logger.error(f"Initialization failed: {e}")
            self._notify_error(f"Initialization failed: {e}")
            return False
    
    def initialize_with_defaults(self) -> bool:
        """
        Initialize with default fleet configuration.
        
        Returns:
            True if initialization successful
        """
        try:
            self._config = Config.default()
            return self.initialize.__wrapped__(self, "")  # Skip YAML parsing
        except:
            # Fall back to full default init
            self._config = Config.default()
            self._vehicle_manager = VehicleManager()
            
            # Create default vehicles
            from .drivers.skydroid_driver import SkydroidDriver
            from .drivers.zsibot_driver import ZsibotDriver
            
            cart = SkydroidDriver(
                system_id=1,
                ip_address="192.168.10.50",
                name="Roabox Cart",
                max_velocity=2.0,
            )
            self._vehicle_manager.register_vehicle(cart)
            
            for i, ip in enumerate(["192.168.10.11", "192.168.10.12", "192.168.10.13"]):
                dog = ZsibotDriver(
                    system_id=11 + i,
                    ip_address=ip,
                    name=f"Zsibot Dog {i+1}",
                    max_velocity=1.0,
                )
                self._vehicle_manager.register_vehicle(dog)
            
            self._estop = EmergencyStop(self._vehicle_manager)
            self._joystick = JoystickProcessor(deadzone=0.05)
            
            return True
    
    def start(self) -> bool:
        """
        Start the middleware in a background thread.
        
        The asyncio event loop runs in a separate thread to avoid
        blocking the Android UI thread.
        
        Returns:
            True if started successfully
        """
        if self._running:
            logger.warning("Already running")
            return True
        
        if self._vehicle_manager is None:
            logger.error("Not initialized")
            return False
        
        try:
            self._running = True
            self._thread = threading.Thread(
                target=self._run_async_loop,
                name="MAVLINK2RC-AsyncLoop",
                daemon=True
            )
            self._thread.start()
            logger.info("MAVLINK2RC started")
            return True
            
        except Exception as e:
            logger.error(f"Start failed: {e}")
            self._notify_error(f"Start failed: {e}")
            self._running = False
            return False
    
    def stop(self) -> None:
        """
        Stop the middleware gracefully.
        
        Sends stop commands to all vehicles before shutting down.
        """
        if not self._running:
            return
        
        logger.info("Stopping MAVLINK2RC...")
        self._running = False
        
        # Stop the event loop
        if self._loop and self._loop.is_running():
            self._loop.call_soon_threadsafe(self._loop.stop)
        
        # Wait for thread to finish
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=5.0)
        
        logger.info("MAVLINK2RC stopped")
    
    def _run_async_loop(self) -> None:
        """Run the asyncio event loop in background thread."""
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        
        try:
            self._loop.run_until_complete(self._async_main())
        except Exception as e:
            logger.error(f"Async loop error: {e}")
            self._notify_error(f"Async loop error: {e}")
        finally:
            self._loop.close()
            self._loop = None
    
    async def _async_main(self) -> None:
        """Main async entry point."""
        # Create and start MAVLink server
        self._mavlink_server = MAVLinkServer(
            listen_ip=self._config.mavlink.listen_ip,
            listen_port=self._config.mavlink.listen_port,
        )
        
        if not await self._mavlink_server.start():
            logger.error("Failed to start MAVLink server")
            return
        
        # Create message handler
        self._message_handler = MessageHandler(
            server=self._mavlink_server,
            vehicle_manager=self._vehicle_manager,
            joystick=self._joystick,
        )
        
        # Create telemetry publisher
        self._telemetry_publisher = TelemetryPublisher(
            server=self._mavlink_server,
            vehicle_manager=self._vehicle_manager,
            heartbeat_rate_hz=self._config.mavlink.heartbeat_rate_hz,
            telemetry_rate_hz=self._config.mavlink.telemetry_rate_hz,
        )
        
        # Connect to all vehicles
        results = await self._vehicle_manager.connect_all()
        connected = sum(1 for v in results.values() if v)
        logger.info(f"Connected to {connected}/{len(results)} vehicles")
        
        # Start telemetry publisher
        await self._telemetry_publisher.start()
        
        # Start watchdog
        if self._watchdog:
            await self._watchdog.start()
        
        # Set initial active vehicle
        vehicles = self._vehicle_manager.get_all_vehicles()
        if vehicles:
            self._vehicle_manager.set_active_vehicle(vehicles[0].system_id)
        
        # Main loop - run until stopped
        while self._running:
            await asyncio.sleep(0.1)
        
        # Cleanup
        logger.info("Cleaning up...")
        
        if self._watchdog:
            await self._watchdog.stop()
        
        if self._estop:
            await self._estop.activate()  # Stop all vehicles on shutdown
        
        if self._telemetry_publisher:
            await self._telemetry_publisher.stop()
        
        await self._vehicle_manager.disconnect_all()
        
        if self._mavlink_server:
            await self._mavlink_server.stop()
    
    # ========================================================================
    # CONTROL METHODS (Called from Kotlin)
    # ========================================================================
    
    def send_joystick(self, x: float, y: float, yaw: float) -> bool:
        """
        Send joystick input to active vehicle.
        
        Args:
            x: Forward/backward (-1 to 1)
            y: Left/right strafe (-1 to 1)
            yaw: Rotation (-1 to 1)
            
        Returns:
            True if command sent successfully
        """
        if not self._running or not self._vehicle_manager:
            return False
        
        vehicle = self._vehicle_manager.get_active_vehicle()
        if vehicle is None or not vehicle.state.armed:
            return False
        
        if vehicle.state.mode not in (VehicleMode.MANUAL, VehicleMode.HOLD):
            return False
        
        # Process through joystick handler (deadzone, scaling)
        vx, vy, yaw_rate = self._joystick.process(x, y, yaw)
        
        # Scale by vehicle's max velocity
        vx *= vehicle.max_velocity
        vy *= vehicle.max_velocity
        yaw_rate *= vehicle.max_yaw_rate
        
        # Send to vehicle
        if self._loop and self._loop.is_running():
            cmd = VelocityCommand(vx=vx, vy=vy, yaw_rate=yaw_rate)
            asyncio.run_coroutine_threadsafe(
                vehicle.send_velocity(cmd),
                self._loop
            )
            
            # Feed watchdog
            if self._watchdog:
                self._watchdog.feed(vehicle.system_id, "command")
            
            return True
        
        return False
    
    def set_active_vehicle(self, system_id: int) -> bool:
        """
        Set the active/focused vehicle.
        
        Args:
            system_id: Vehicle system ID to make active
            
        Returns:
            True if vehicle exists and was made active
        """
        if self._vehicle_manager:
            success = self._vehicle_manager.set_active_vehicle(system_id)
            
            # Switch video stream
            if success and self._stream_controller and self._loop:
                asyncio.run_coroutine_threadsafe(
                    self._stream_controller.set_active_vehicle(system_id),
                    self._loop
                )
            
            return success
        return False
    
    def arm_vehicle(self, system_id: int) -> bool:
        """
        Arm a vehicle (also captures RTS origin).
        
        Args:
            system_id: Vehicle to arm
            
        Returns:
            True if armed successfully
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            success = vehicle.arm()
            
            if success:
                # Create mission executor for this vehicle
                origin = RTSOrigin.from_gps(
                    vehicle.state.latitude,
                    vehicle.state.longitude,
                    vehicle.state.altitude,
                    vehicle.state.yaw
                )
                
                executor = MissionExecutor(vehicle)
                executor.set_origin(origin)
                self._mission_executors[system_id] = executor
                
                logger.info(f"Vehicle {system_id} armed, RTS origin captured")
            
            return success
        return False
    
    def disarm_vehicle(self, system_id: int) -> bool:
        """
        Disarm a vehicle.
        
        Args:
            system_id: Vehicle to disarm
            
        Returns:
            True if disarmed successfully
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            return vehicle.disarm()
        return False
    
    def set_mode(self, system_id: int, mode: str) -> bool:
        """
        Set vehicle mode.
        
        Args:
            system_id: Vehicle ID
            mode: Mode name ("MANUAL", "HOLD", "MISSION", "RTL")
            
        Returns:
            True if mode set successfully
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            mode_map = {
                "MANUAL": VehicleMode.MANUAL,
                "HOLD": VehicleMode.HOLD,
                "MISSION": VehicleMode.MISSION,
                "RTL": VehicleMode.RTL,
            }
            if mode.upper() in mode_map:
                return vehicle.set_mode(mode_map[mode.upper()])
        return False
    
    def emergency_stop(self) -> bool:
        """
        Trigger global emergency stop on ALL vehicles.
        
        Returns:
            True if E-Stop activated
        """
        logger.warning("EMERGENCY STOP triggered from Android")
        
        if self._estop and self._loop and self._loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self._estop.activate(),
                self._loop
            )
            
            if self._on_estop_activated:
                self._on_estop_activated()
            
            return True
        return False
    
    def clear_emergency_stop(self) -> bool:
        """
        Clear emergency stop state.
        
        Returns:
            True if cleared
        """
        if self._estop and self._loop and self._loop.is_running():
            asyncio.run_coroutine_threadsafe(
                self._estop.deactivate(),
                self._loop
            )
            return True
        return False
    
    def set_gimbal(self, pan: float, tilt: float) -> bool:
        """
        Set gimbal position on active vehicle (if supported).
        
        Args:
            pan: Pan angle (-1 to 1, normalized)
            tilt: Tilt angle (-1 to 1, normalized)
            
        Returns:
            True if command sent
        """
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        if vehicle and hasattr(vehicle, 'set_gimbal') and self._loop:
            asyncio.run_coroutine_threadsafe(
                vehicle.set_gimbal(pan, tilt),
                self._loop
            )
            return True
        return False
    
    def set_zoom(self, zoom: float) -> bool:
        """
        Set camera zoom level.
        
        Args:
            zoom: Zoom level (0 to 1)
            
        Returns:
            True if command sent
        """
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        if vehicle and hasattr(vehicle, 'set_zoom') and self._loop:
            asyncio.run_coroutine_threadsafe(
                vehicle.set_zoom(zoom),
                self._loop
            )
            return True
        return False
    
    # ========================================================================
    # STATE QUERY METHODS (Called from Kotlin)
    # ========================================================================
    
    def get_vehicle_state(self, system_id: int) -> Optional[Dict[str, Any]]:
        """
        Get current state of a vehicle as a dictionary.
        
        Args:
            system_id: Vehicle to query
            
        Returns:
            Dict with vehicle state, or None if not found
        """
        vehicle = self._vehicle_manager.get_vehicle(system_id) if self._vehicle_manager else None
        if vehicle:
            state = vehicle.get_state()
            return {
                'system_id': state.system_id,
                'name': vehicle.name,
                'connected': vehicle.connected,
                'x': state.x,
                'y': state.y,
                'z': state.z,
                'roll': state.roll,
                'pitch': state.pitch,
                'yaw': state.yaw,
                'vx': state.vx,
                'vy': state.vy,
                'yaw_rate': state.yaw_rate,
                'latitude': state.latitude,
                'longitude': state.longitude,
                'altitude': state.altitude,
                'gps_fix': state.gps_fix,
                'satellites': state.satellites,
                'armed': state.armed,
                'mode': state.mode.name,
                'battery_percent': state.battery_percent,
                'battery_voltage': state.battery_voltage,
                'origin_lat': state.origin_lat,
                'origin_lon': state.origin_lon,
            }
        return None
    
    def get_all_vehicle_states(self) -> List[Dict[str, Any]]:
        """
        Get state of all vehicles.
        
        Returns:
            List of vehicle state dictionaries
        """
        states = []
        if self._vehicle_manager:
            for vehicle in self._vehicle_manager.get_all_vehicles():
                state = self.get_vehicle_state(vehicle.system_id)
                if state:
                    states.append(state)
        return states
    
    def get_all_vehicle_ids(self) -> List[int]:
        """
        Get list of all registered vehicle system IDs.
        
        Returns:
            List of system IDs
        """
        if self._vehicle_manager:
            return [v.system_id for v in self._vehicle_manager.get_all_vehicles()]
        return []
    
    def get_active_vehicle_id(self) -> Optional[int]:
        """
        Get system ID of currently active vehicle.
        
        Returns:
            System ID or None
        """
        vehicle = self._vehicle_manager.get_active_vehicle() if self._vehicle_manager else None
        return vehicle.system_id if vehicle else None
    
    def get_active_stream_url(self) -> Optional[str]:
        """
        Get RTSP URL of currently active video stream.
        
        Returns:
            RTSP URL or None
        """
        if self._stream_controller:
            return self._stream_controller.get_active_url()
        return None
    
    def is_running(self) -> bool:
        """Check if middleware is running."""
        return self._running
    
    def is_estop_active(self) -> bool:
        """Check if emergency stop is active."""
        return self._estop.active if self._estop else False
    
    # ========================================================================
    # CALLBACK REGISTRATION (Called from Kotlin)
    # ========================================================================
    
    def set_on_vehicle_state_changed(self, callback: Callable[[int, Dict], None]) -> None:
        """
        Register callback for vehicle state changes.
        
        Args:
            callback: Function(system_id, state_dict)
        """
        self._on_vehicle_state_changed = callback
    
    def set_on_connection_changed(self, callback: Callable[[int, bool], None]) -> None:
        """
        Register callback for connection state changes.
        
        Args:
            callback: Function(system_id, connected)
        """
        self._on_connection_changed = callback
    
    def set_on_mode_changed(self, callback: Callable[[int, str], None]) -> None:
        """
        Register callback for mode changes.
        
        Args:
            callback: Function(system_id, mode_name)
        """
        self._on_mode_changed = callback
    
    def set_on_error(self, callback: Callable[[str], None]) -> None:
        """
        Register callback for errors.
        
        Args:
            callback: Function(error_message)
        """
        self._on_error = callback
    
    def set_on_estop_activated(self, callback: Callable[[], None]) -> None:
        """
        Register callback for E-Stop activation.
        
        Args:
            callback: Function()
        """
        self._on_estop_activated = callback
    
    def _notify_error(self, message: str) -> None:
        """Notify error callback."""
        logger.error(message)
        if self._on_error:
            try:
                self._on_error(message)
            except Exception as e:
                logger.error(f"Error callback failed: {e}")


# ============================================================================
# MODULE-LEVEL FUNCTIONS (Simple Chaquopy access)
# ============================================================================

_bridge: Optional[MAVLINK2RCBridge] = None


def get_bridge() -> MAVLINK2RCBridge:
    """Get the bridge singleton instance."""
    global _bridge
    if _bridge is None:
        _bridge = MAVLINK2RCBridge.get_instance()
    return _bridge


def initialize(config_yaml: str) -> bool:
    """Initialize the middleware with YAML config."""
    return get_bridge().initialize(config_yaml)


def initialize_defaults() -> bool:
    """Initialize with default fleet configuration."""
    return get_bridge().initialize_with_defaults()


def start() -> bool:
    """Start the middleware."""
    return get_bridge().start()


def stop() -> None:
    """Stop the middleware."""
    get_bridge().stop()


def send_joystick(x: float, y: float, yaw: float) -> bool:
    """Send joystick input to active vehicle."""
    return get_bridge().send_joystick(x, y, yaw)


def set_active_vehicle(system_id: int) -> bool:
    """Set the active vehicle."""
    return get_bridge().set_active_vehicle(system_id)


def arm_vehicle(system_id: int) -> bool:
    """Arm a vehicle."""
    return get_bridge().arm_vehicle(system_id)


def disarm_vehicle(system_id: int) -> bool:
    """Disarm a vehicle."""
    return get_bridge().disarm_vehicle(system_id)


def emergency_stop() -> bool:
    """Trigger global emergency stop."""
    return get_bridge().emergency_stop()


def get_vehicle_state(system_id: int) -> Optional[Dict[str, Any]]:
    """Get vehicle state as dictionary."""
    return get_bridge().get_vehicle_state(system_id)


def get_all_vehicle_states() -> List[Dict[str, Any]]:
    """Get all vehicle states."""
    return get_bridge().get_all_vehicle_states()


def is_running() -> bool:
    """Check if middleware is running."""
    return get_bridge().is_running()

"""
MAVLINK2RC - Virtual Autopilot Middleware

Main entry point for the MAVLINK2RC system.
"""

import asyncio
import argparse
import logging
import signal
import sys
from pathlib import Path

from .core.config import Config
from .core.vehicle_manager import VehicleManager
from .drivers.zsibot_driver import ZsibotDriver
from .drivers.skydroid_driver import SkydroidDriver
from .mavlink_handler.mavlink_server import MAVLinkServer
from .mavlink_handler.message_handler import MessageHandler
from .mavlink_handler.telemetry_publisher import TelemetryPublisher
from .navigation.pid_controller import JoystickProcessor
from .safety.estop import EmergencyStop
from .safety.watchdog import Watchdog, LatencyMonitor
from .video.stream_controller import StreamController, VideoCodec


# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)


class MAVLINK2RC:
    """
    Main application class for MAVLINK2RC middleware.
    """
    
    def __init__(self, config: Config):
        """
        Initialize MAVLINK2RC.
        
        Args:
            config: Application configuration
        """
        self.config = config
        
        # Core components
        self.vehicle_manager = VehicleManager()
        self.mavlink_server: MAVLinkServer = None
        self.message_handler: MessageHandler = None
        self.telemetry_publisher: TelemetryPublisher = None
        
        # Safety components
        self.estop: EmergencyStop = None
        self.watchdog: Watchdog = None
        self.latency_monitor: LatencyMonitor = None
        
        # Video control
        self.stream_controller: StreamController = None
        
        # Joystick processor
        self.joystick = JoystickProcessor(
            deadzone=config.joystick.deadzone,
            max_velocity=1.0,  # Will be set per-vehicle
            max_yaw_rate=0.785,
        )
        
        # Running state
        self._running = False
        self._shutdown_event = asyncio.Event()
    
    async def initialize(self) -> bool:
        """
        Initialize all components.
        
        Returns:
            True if initialization successful
        """
        logger.info("Initializing MAVLINK2RC...")
        
        try:
            # Create vehicles from config
            self._create_vehicles()
            
            # Create MAVLink server
            self.mavlink_server = MAVLinkServer(
                listen_ip=self.config.mavlink.listen_ip,
                listen_port=self.config.mavlink.listen_port,
            )
            
            # Create message handler
            self.message_handler = MessageHandler(
                server=self.mavlink_server,
                vehicle_manager=self.vehicle_manager,
                joystick=self.joystick,
            )
            
            # Create telemetry publisher
            self.telemetry_publisher = TelemetryPublisher(
                server=self.mavlink_server,
                vehicle_manager=self.vehicle_manager,
                heartbeat_rate_hz=self.config.mavlink.heartbeat_rate_hz,
                telemetry_rate_hz=self.config.mavlink.telemetry_rate_hz,
            )
            
            # Create safety components
            self.estop = EmergencyStop(self.vehicle_manager)
            self.watchdog = Watchdog(
                vehicle_manager=self.vehicle_manager,
                command_timeout_ms=self.config.safety.watchdog_timeout_ms,
                heartbeat_timeout_ms=self.config.safety.heartbeat_timeout_ms,
            )
            self.latency_monitor = LatencyMonitor(
                warning_threshold_ms=self.config.safety.latency_warning_ms,
                critical_threshold_ms=self.config.safety.latency_critical_ms,
            )
            
            # Create video controller
            self.stream_controller = StreamController(
                rtsp_port=self.config.video.rtsp_port
            )
            self._register_video_streams()
            
            # Wire up callbacks
            self._setup_callbacks()
            
            logger.info("Initialization complete")
            return True
            
        except Exception as e:
            logger.error(f"Initialization failed: {e}")
            return False
    
    def _create_vehicles(self) -> None:
        """Create vehicle instances from configuration."""
        for vehicle_cfg in self.config.vehicles:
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
            
            self.vehicle_manager.register_vehicle(vehicle)
            logger.info(f"Created vehicle: {vehicle}")
    
    def _register_video_streams(self) -> None:
        """Register video streams for all vehicles."""
        for vehicle_cfg in self.config.vehicles:
            codec = VideoCodec.H264
            if self.config.video.default_codec.lower() == "h265":
                codec = VideoCodec.H265
            
            self.stream_controller.register_stream(
                system_id=vehicle_cfg.system_id,
                ip_address=vehicle_cfg.ip_address,
                port=self.config.video.rtsp_port,
                codec=codec,
            )
    
    def _setup_callbacks(self) -> None:
        """Wire up component callbacks."""
        # Active vehicle change -> video stream switch
        def on_active_changed(system_id):
            asyncio.create_task(
                self.stream_controller.set_active_vehicle(system_id)
            )
        
        self.vehicle_manager.on_active_changed(on_active_changed)
        
        # Latency monitor -> video quality
        self.latency_monitor.on_warning(
            lambda rtt: asyncio.create_task(
                self.stream_controller.handle_latency_warning(rtt)
            )
        )
        self.latency_monitor.on_critical(
            lambda rtt: asyncio.create_task(
                self.stream_controller.handle_latency_critical(rtt)
            )
        )
    
    async def start(self) -> None:
        """Start the MAVLINK2RC system."""
        logger.info("Starting MAVLINK2RC...")
        
        self._running = True
        
        # Start MAVLink server
        if not await self.mavlink_server.start():
            raise RuntimeError("Failed to start MAVLink server")
        
        # Connect to all vehicles
        results = await self.vehicle_manager.connect_all()
        connected = sum(1 for v in results.values() if v)
        logger.info(f"Connected to {connected}/{len(results)} vehicles")
        
        # Start telemetry publisher
        await self.telemetry_publisher.start()
        
        # Start watchdog
        await self.watchdog.start()
        
        # Set initial active vehicle
        vehicles = self.vehicle_manager.get_all_vehicles()
        if vehicles:
            self.vehicle_manager.set_active_vehicle(vehicles[0].system_id)
        
        logger.info("MAVLINK2RC started successfully")
        logger.info(f"Listening for MAVLink on port {self.config.mavlink.listen_port}")
    
    async def stop(self) -> None:
        """Stop the MAVLINK2RC system."""
        logger.info("Stopping MAVLINK2RC...")
        
        self._running = False
        
        # Stop watchdog first
        if self.watchdog:
            await self.watchdog.stop()
        
        # Emergency stop all vehicles
        if self.estop:
            await self.estop.activate()
        
        # Stop telemetry
        if self.telemetry_publisher:
            await self.telemetry_publisher.stop()
        
        # Disconnect vehicles
        await self.vehicle_manager.disconnect_all()
        
        # Stop MAVLink server
        if self.mavlink_server:
            await self.mavlink_server.stop()
        
        logger.info("MAVLINK2RC stopped")
    
    async def run(self) -> None:
        """Run the main application loop."""
        await self.start()
        
        try:
            # Wait for shutdown signal
            await self._shutdown_event.wait()
        finally:
            await self.stop()
    
    def request_shutdown(self) -> None:
        """Request graceful shutdown."""
        logger.info("Shutdown requested")
        self._shutdown_event.set()


def parse_args():
    """Parse command line arguments."""
    parser = argparse.ArgumentParser(
        description="MAVLINK2RC - Virtual Autopilot Middleware"
    )
    parser.add_argument(
        "--config", "-c",
        type=str,
        help="Path to configuration file (YAML)"
    )
    parser.add_argument(
        "--port", "-p",
        type=int,
        default=14550,
        help="MAVLink UDP port (default: 14550)"
    )
    parser.add_argument(
        "--verbose", "-v",
        action="store_true",
        help="Enable verbose logging"
    )
    return parser.parse_args()


async def main():
    """Main entry point."""
    args = parse_args()
    
    # Configure logging level
    if args.verbose:
        logging.getLogger().setLevel(logging.DEBUG)
    
    # Load configuration
    if args.config and Path(args.config).exists():
        config = Config.load(args.config)
        logger.info(f"Loaded configuration from {args.config}")
    else:
        config = Config.default()
        logger.info("Using default configuration")
    
    # Override port if specified
    if args.port:
        config.mavlink.listen_port = args.port
    
    # Create application
    app = MAVLINK2RC(config)
    
    # Setup signal handlers
    loop = asyncio.get_event_loop()
    
    def signal_handler():
        app.request_shutdown()
    
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, signal_handler)
    
    # Initialize and run
    if not await app.initialize():
        logger.error("Failed to initialize, exiting")
        sys.exit(1)
    
    await app.run()


def run():
    """Entry point for console script."""
    asyncio.run(main())


if __name__ == "__main__":
    run()
